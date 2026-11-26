"""Detector node (SPEC_PERCEPTION.md section 6.1)."""

import os
import threading
import time
from typing import Dict, List, Tuple

import cv2

from ament_index_python.packages import get_package_share_directory
from lite3_interfaces.msg import MissionState
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header
from vision_msgs.msg import (
    Detection2D, Detection2DArray, ObjectHypothesisWithPose)

from lite3_perception import contract_qos, internal_qos
from lite3_perception.camera_io import subscribe_image
from lite3_perception.core.camera_health import fallback_rate, FrameWatch
from lite3_perception.core.detection import (
    ClassMap, DebugImageGate, Detection, DetectionConfigError, draw_detections,
    LatestSlots, load_yaml, postprocess, preprocess, RateGate,
    scale_to_camera)
from lite3_perception.core.images import (
    decode_compressed, decode_raw, downscale_to_width, encode_jpeg,
    ImageDecodeError)
from lite3_perception.core.openvino_model import (
    load_model_info, ModelLoadError, OpenVinoDetector, resolve_model_dir)
from lite3_perception.core.tape import (
    box_endpoints, find_tape, RotatedBox, TapeParams, to_box)
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, INTEGER, STRING, STRING_ARRAY,
    declare_cameras, declare_typed)

REDUCED_RATE_STATES = (MissionState.STATE_ON_STAIRS,
                       MissionState.STATE_ON_TERRAIN)
# Nothing scores after the run, and launch_seq needs the CPU (IMU rate).
IDLE_STATES = (MissionState.STATE_LAUNCH_ALIGN,)
WORKER_POLL_S = 0.5
HEALTH_PERIOD_S = 0.5


def _stamp_s(header: Header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def to_detection_array(header: Header, detections: List[Detection],
                       lines: Tuple[Tuple[str, float, RotatedBox], ...] = ()
                       ) -> Detection2DArray:
    """
    Convert detections in source pixels to vision_msgs (image header).

    lines are (class, score, rotated box) floor lines (the final-cell
    tape, spec 8.6): centre, theta, size_x = length, size_y = thickness.
    """
    out = Detection2DArray(header=header)
    for class_name, score, box in lines:
        det = Detection2D(header=header)
        det.bbox.center.position.x = box.cx
        det.bbox.center.position.y = box.cy
        det.bbox.center.theta = box.theta
        det.bbox.size_x = box.length
        det.bbox.size_y = box.thickness
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = class_name
        hyp.hypothesis.score = score
        det.results.append(hyp)
        out.detections.append(det)
    for d in detections:
        det = Detection2D(header=header)
        cx, cy = d.center
        w, h = d.size
        det.bbox.center.position.x = cx
        det.bbox.center.position.y = cy
        det.bbox.size_x = w
        det.bbox.size_y = h
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = d.class_name
        hyp.hypothesis.score = d.score
        det.results.append(hyp)
        out.detections.append(det)
    return out


class DetectorNode(Node):
    """Closed-set object detection on all cameras."""

    def __init__(self) -> None:
        super().__init__('detector')
        self._closing = False
        p = self._params = declare_typed(self, {
            'detections_topic_prefix': STRING,
            'debug_image_topic_prefix': STRING,
            'mission_state_topic': STRING,
            'classes_path': STRING,
            'class_map': STRING,
            'model_path': STRING,
            'device': STRING,
            'num_threads': INTEGER,
            'imgsz': INTEGER,
            'score_threshold': DOUBLE,
            'nms_iou': DOUBLE,
            'max_detections': INTEGER,
            'reduced_rate_cameras': STRING_ARRAY,
            'side_rate_reduced_hz': DOUBLE,
            'fallback_camera': STRING,
            'fallback_watch_cameras': STRING_ARRAY,
            'fallback_rate_hz': DOUBLE_ARRAY,
            'camera_lost_s': DOUBLE,
            'camera_startup_s': DOUBLE,
            'publish_debug_image': BOOL,
            'debug_image_max_width': INTEGER,
            'debug_image_rate_hz': DOUBLE,
            'debug_jpeg_quality': INTEGER,
            'stats_log_period_s': DOUBLE,
            'tape_cameras': STRING_ARRAY,
            'tape_class': STRING,
            'tape_hue_low_max': INTEGER,
            'tape_hue_high_min': INTEGER,
            'tape_sat_min': INTEGER,
            'tape_val_min': INTEGER,
            'tape_roi_top': DOUBLE,
            'tape_min_length_px': DOUBLE,
            'tape_max_thickness_px': DOUBLE,
            'tape_min_coverage': DOUBLE,
            'tape_max_angle_deg': DOUBLE,
        })
        self._cameras = {c.name: c for c in declare_cameras(self)}
        # Read by image_relay (6.8) to check both machines run one commit.
        self.declare_parameter('build_commit', 'unknown',
                               ParameterDescriptor(read_only=True))
        self._info_size: Dict[str, tuple] = {}
        self._load_model_or_exit()

        unknown = set(p['reduced_rate_cameras']) - set(self._cameras)
        if unknown:
            self.get_logger().fatal(
                f'reduced_rate_cameras has unknown cameras: {sorted(unknown)}')
            raise SystemExit(1)
        self._check_fallback()
        unknown = set(p['tape_cameras']) - set(self._cameras)
        if unknown:
            self.get_logger().fatal(
                f'tape_cameras has unknown cameras: {sorted(unknown)}')
            raise SystemExit(1)
        self._tape_cameras = frozenset(p['tape_cameras'])
        self._tape = TapeParams(
            hue_low_max=p['tape_hue_low_max'],
            hue_high_min=p['tape_hue_high_min'],
            sat_min=p['tape_sat_min'], val_min=p['tape_val_min'],
            roi_top=p['tape_roi_top'],
            min_length_px=p['tape_min_length_px'],
            max_thickness_px=p['tape_max_thickness_px'],
            min_coverage=p['tape_min_coverage'],
            max_angle_deg=p['tape_max_angle_deg'])

        self._gates = {name: RateGate(cam.detector_rate_hz)
                       for name, cam in self._cameras.items()}
        self._debug_gates = {name: DebugImageGate(p['debug_image_rate_hz'])
                             for name in self._cameras}
        self._reduced = False
        self._idle = False
        self._watch = FrameWatch(p['fallback_watch_cameras'],
                                 p['camera_lost_s'], p['camera_startup_s'],
                                 time.monotonic())
        self._lost = frozenset()
        self._slots = LatestSlots()
        self._stats_lock = threading.Lock()
        self._processed: Dict[str, int] = {n: 0 for n in self._cameras}
        self._infer_s: Dict[str, float] = {n: 0.0 for n in self._cameras}
        self._tape_s: Dict[str, float] = {n: 0.0 for n in self._cameras}
        self._tape_found: Dict[str, int] = {n: 0 for n in self._cameras}

        prefix = p['detections_topic_prefix']
        self._detection_pubs = {
            name: self.create_publisher(
                Detection2DArray, f'{prefix}/{name}', internal_qos.INTERNAL)
            for name in self._cameras
        }
        self._debug_pubs = {}
        if p['publish_debug_image']:
            dprefix = p['debug_image_topic_prefix']
            for name in self._cameras:
                topic = f'{dprefix}/{name}/image'
                self._debug_pubs[name] = (
                    self.create_publisher(Image, topic, 1),
                    self.create_publisher(
                        CompressedImage, topic + '/compressed', 1))

        self._image_subs = [
            subscribe_image(self, cam, self._image_callback(name))
            for name, cam in self._cameras.items()
        ]
        # camera_info sizes, to publish boxes from downscaled relay frames
        # in camera_info pixels (6.1).
        self._info_subs = [
            self.create_subscription(
                CameraInfo, cam.info_topic, self._info_callback(name),
                qos_profile_sensor_data)
            for name, cam in self._cameras.items() if cam.info_topic
        ]
        self._state_sub = self.create_subscription(
            MissionState, p['mission_state_topic'], self._on_mission_state,
            contract_qos.MISSION_STATE)
        self._stats_timer = self.create_timer(
            p['stats_log_period_s'], self._log_stats)
        if p['fallback_camera']:
            self.create_timer(HEALTH_PERIOD_S, self._on_health)

        self._worker = threading.Thread(
            target=self._work, name='detector_worker', daemon=True)
        self._worker.start()
        self.get_logger().info(
            f'detector started (commit '
            f'{self.get_parameter("build_commit").value}): model '
            f'{self._model.info.model_dir} '
            f'({self._params["device"]}, {p["num_threads"]} threads); '
            + ', '.join(f'{n} {c.detector_rate_hz:g} Hz'
                        for n, c in self._cameras.items()))

    # ------------------------------------------------------------ start-up

    def _load_model_or_exit(self) -> None:
        p = self._params
        try:
            models_root = os.path.join(
                get_package_share_directory('lite3_perception'), 'models')
            info = load_model_info(
                resolve_model_dir(p['model_path'], models_root))
            if info.imgsz != p['imgsz']:
                raise ModelLoadError(
                    f'model input size {info.imgsz} != imgsz {p["imgsz"]}')
            self._class_map = ClassMap.build(
                load_yaml(p['classes_path']), p['class_map'], info.names)
            self._model = OpenVinoDetector(
                info, p['device'], p['num_threads'])
        except (ModelLoadError, DetectionConfigError, OSError) as e:
            self.get_logger().fatal(f'detector model not usable: {e}')
            raise SystemExit(1) from e

    def _check_fallback(self) -> None:
        p = self._params
        fallback, watched = p['fallback_camera'], p['fallback_watch_cameras']
        problem = None
        if fallback and fallback not in self._cameras:
            problem = f'fallback_camera {fallback} is not a camera'
        elif set(watched) - set(self._cameras):
            problem = 'fallback_watch_cameras has unknown cameras'
        elif fallback and (fallback in watched
                           or fallback in p['reduced_rate_cameras']):
            problem = ('fallback_camera must not be watched or in '
                       'reduced_rate_cameras')
        if problem:
            self.get_logger().fatal(problem)
            raise SystemExit(1)

    # ------------------------------------------------------------ executor

    def _image_callback(self, camera: str):
        def cb(msg) -> None:
            self._watch.seen(camera, time.monotonic())
            if self._idle:
                return
            stamp = _stamp_s(msg.header)
            if self._gates[camera].offer(stamp):
                self._slots.put(camera, stamp, msg)
        return cb

    def _info_callback(self, camera: str):
        def cb(msg: CameraInfo) -> None:
            self._info_size[camera] = (msg.width, msg.height)
        return cb

    def _on_mission_state(self, msg: MissionState) -> None:
        idle = msg.state in IDLE_STATES
        if idle != self._idle:
            self._idle = idle
            self.get_logger().info('idle (launch align)' if idle
                                   else 'no longer idle')
        reduced = msg.state in REDUCED_RATE_STATES
        if reduced == self._reduced:
            return
        self._reduced = reduced
        for name in self._params['reduced_rate_cameras']:
            rate = (self._params['side_rate_reduced_hz'] if reduced
                    else self._cameras[name].detector_rate_hz)
            self._gates[name].set_rate(rate)
        self.get_logger().info(
            'side cameras at reduced rate' if reduced
            else 'side cameras at normal rate')

    def _on_health(self) -> None:
        lost = self._watch.lost(time.monotonic())
        if lost == self._lost:
            return
        self._lost = lost
        p = self._params
        name = p['fallback_camera']
        rate = fallback_rate(self._cameras[name].detector_rate_hz,
                             p['fallback_rate_hz'], len(lost))
        self._gates[name].set_rate(rate)
        self.get_logger().warn(
            f'no frames from {", ".join(sorted(lost))}: {name} at '
            f'{rate:g} Hz' if lost else f'all watched cameras sending: '
            f'{name} at {rate:g} Hz')

    def fallback_state(self):
        """Lost watched cameras and the fallback camera's rate (tests)."""
        name = self._params['fallback_camera']
        return self._lost, self._gates[name].rate_hz if name else None

    def _log_stats(self) -> None:
        with self._stats_lock:
            processed = dict(self._processed)
            infer_s = dict(self._infer_s)
            tape_s = dict(self._tape_s)
            tape_found = dict(self._tape_found)
            for name in self._cameras:
                self._processed[name] = 0
                self._infer_s[name] = 0.0
                self._tape_s[name] = 0.0
                self._tape_found[name] = 0
        period = self._params['stats_log_period_s']
        parts = []
        for name in self._cameras:
            n = processed[name]
            ms = 1000.0 * infer_s[name] / n if n else 0.0
            part = f'{name} {n / period:.1f} Hz {ms:.0f} ms'
            if name in self._tape_cameras and n:
                part += (f' (tape {1000.0 * tape_s[name] / n:.1f} ms, '
                         f'{tape_found[name]} lines)')
            parts.append(part)
        replaced = sum(self._slots.replaced.values())
        self.get_logger().info(
            'detector: ' + ', '.join(parts) + f'; replaced {replaced}')

    # ------------------------------------------------------------ worker

    def _work(self) -> None:
        while True:
            taken = self._slots.take(WORKER_POLL_S)
            if taken is None:
                if self._closing:
                    return
                continue
            camera, msg = taken
            try:
                self._process(camera, msg)
            except ImageDecodeError as e:
                self.get_logger().error(
                    f'{camera}: {e}', throttle_duration_sec=5.0)
            except Exception as e:  # keep detecting on the other frames
                self.get_logger().error(
                    f'{camera}: {type(e).__name__}: {e}',
                    throttle_duration_sec=5.0)

    def _process(self, camera: str, msg) -> None:
        if isinstance(msg, CompressedImage):
            img = decode_compressed(bytes(msg.data))
        else:
            img = decode_raw(bytes(msg.data), msg.width, msg.height,
                             msg.step, msg.encoding)
        p = self._params
        t0 = time.monotonic()
        tensor, lb = preprocess(img, p['imgsz'])
        output = self._model.infer(tensor)
        detections = postprocess(
            output, lb, self._class_map, p['score_threshold'],
            p['nms_iou'], p['max_detections'])
        info_w, info_h = self._info_size.get(camera, (0, 0))
        detections = scale_to_camera(detections, img.shape[1], img.shape[0],
                                     info_w, info_h)
        elapsed = time.monotonic() - t0
        line, tape_s = self._find_tape(camera, img, info_w, info_h)
        lines = ((p['tape_class'], line.score, to_box(line, *self._scale(
            img, info_w, info_h))),) if line is not None else ()
        self._detection_pubs[camera].publish(
            to_detection_array(msg.header, detections, lines))
        with self._stats_lock:
            self._processed[camera] += 1
            self._infer_s[camera] += elapsed
            self._tape_s[camera] += tape_s
            self._tape_found[camera] += line is not None
        if camera in self._debug_pubs:
            raw_pub, jpeg_pub = self._debug_pubs[camera]
            subs = (raw_pub.get_subscription_count()
                    + jpeg_pub.get_subscription_count())
            if self._debug_gates[camera].want(_stamp_s(msg.header), subs):
                self._publish_debug(camera, msg.header, img, detections,
                                    line)

    @staticmethod
    def _scale(img, info_w: int, info_h: int) -> Tuple[float, float]:
        """Decoded-frame pixels -> camera_info pixels (as scale_to_camera)."""
        h, w = img.shape[:2]
        if not (info_w and info_h):
            return 1.0, 1.0
        return info_w / w, info_h / h

    def _find_tape(self, camera: str, img, info_w: int, info_h: int):
        """Find the final-cell tape in a frame (spec 8.6); return it and the time."""
        if camera not in self._tape_cameras:
            return None, 0.0
        t0 = time.monotonic()
        line = find_tape(img, self._tape)
        return line, time.monotonic() - t0

    def _publish_debug(self, camera: str, header: Header, img,
                       detections: List[Detection], line=None) -> None:
        drawn = draw_detections(img, detections)
        if line is not None:
            box = to_box(line)
            a, b = box_endpoints(box.cx, box.cy, box.theta, box.length)
            cv2.line(drawn, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])),
                     (0, 255, 0), 3)
        small = downscale_to_width(drawn, self._params['debug_image_max_width'])
        raw_pub, jpeg_pub = self._debug_pubs[camera]
        h, w = small.shape[:2]
        # Each form only for its own subscribers: the laptop takes the JPEG.
        if raw_pub.get_subscription_count() > 0:
            raw_pub.publish(Image(header=header, height=h, width=w,
                                  encoding='bgr8', is_bigendian=0, step=w * 3,
                                  data=small.tobytes()))
        if jpeg_pub.get_subscription_count() > 0:
            jpeg_pub.publish(CompressedImage(
                header=header, format='jpeg',
                data=encode_jpeg(small, self._params['debug_jpeg_quality'])))

    def destroy_node(self) -> None:
        """Stop the worker, then destroy the node."""
        self._closing = True
        slots = getattr(self, '_slots', None)  # absent if start-up failed
        if slots is not None:
            slots.close()
        worker = getattr(self, '_worker', None)
        if worker is not None:
            worker.join(timeout=2.0)
        super().destroy_node()


def main(args=None) -> None:
    """Run the detector node."""
    run(DetectorNode, args)


if __name__ == '__main__':
    main()
