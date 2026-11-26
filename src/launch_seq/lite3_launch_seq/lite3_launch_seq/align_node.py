"""
align_node: turn on the spot until the balloon is centred (spec section 7).

Thin wrapper: converts messages to plain values, calls core/, publishes.
Parameters are declared typed with no defaults; values come from config/.
"""

import array
import math
import os
import threading
import time
from typing import Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from lite3_interfaces.msg import LaunchStatus, MissionState
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.exceptions import InvalidHandle
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu

from lite3_launch_seq import contract_qos
from lite3_launch_seq.core import aligner as al
from lite3_launch_seq.core import balloon, ball_yolo, images, sphere
from lite3_launch_seq.core.heading import GyroHeading, OrientationHeading

D = Parameter.Type.DOUBLE
I = Parameter.Type.INTEGER  # noqa: E741
S = Parameter.Type.STRING
IA = Parameter.Type.INTEGER_ARRAY
B = Parameter.Type.BOOL

PARAMS = {
    'mission_state_topic': S, 'image_topic': S, 'image_transport': S,
    'imu_topic': S, 'camera_info_topic': S, 'cmd_vel_topic': S,
    'status_topic': S,
    'debug_image_topic': S,
    'control_rate_hz': D, 'detect_rate_hz': D, 'status_rate_hz': D,
    'debug_rate_hz': D, 'debug_width_px': I, 'debug_jpeg_quality': I,
    'input_timeout_s': D, 'heading_source': S, 'gyro_bias_z': D,
    'gyro_max_dt_s': D,
    'kp': D, 'max_w': D, 'min_w': D, 'tolerance_px': D, 'hold_s': D,
    'detection_timeout_s': D, 'min_confidence': D, 'max_align_s': D,
    'max_yaw_deg': D, 'yaw_margin_deg': D, 'zero_burst_s': D,
    'near_px': D, 'pulse_w': D, 'pulse_gain': D, 'pulse_max_s': D,
    'settle_s': D, 'camera_fx_px': D,
    'detector_backend': S,
    'balloon.hue_ranges': IA, 'balloon.min_saturation': I,
    'balloon.min_value': I, 'balloon.detect_width_px': I,
    'balloon.blur_px': I, 'balloon.morph_px': I, 'balloon.min_area_px': D,
    'balloon.max_area_frac': D, 'balloon.min_circularity': D,
    'balloon.min_solidity': D, 'balloon.max_aspect': D,
    'balloon.max_rect_fill': D,
    'balloon.track_gate_px': D, 'balloon.track_bonus': D,
    'sphere.detect_width_px': I, 'sphere.blur_px': I,
    'sphere.min_radius_px': D, 'sphere.max_radius_px': D,
    'sphere.hough_dp': D, 'sphere.hough_min_dist_px': D,
    'sphere.canny_high': D, 'sphere.hough_perfectness': D,
    'sphere.max_candidates': I, 'sphere.edge_samples': I,
    'sphere.edge_grad_min': D, 'sphere.min_edge_support': D,
    'sphere.min_orientation_cover': D, 'sphere.max_interior_std': D,
    'sphere.min_contrast': D, 'sphere.track_gate_px': D,
    'sphere.track_bonus': D,
    'yolo.model': S, 'yolo.class_name': S, 'yolo.min_score': D,
    'yolo.nms_iou': D, 'yolo.threads': I, 'yolo.refine': B,
    'yolo.refine_margin': D, 'yolo.track_gate_px': D,
    'yolo.track_bonus': D,
}


def to_reference(cx: float, width: int, fx_actual: Optional[float],
                 fx_ref: float) -> Tuple[float, int]:
    """
    Error from the image centre and image width, in the reference camera.

    The aligner's pixel parameters were tuned for a camera of focal length
    fx_ref (640 px wide, 69.6 deg). Scaling by fx_ref / fx_actual gives the
    same angle on any resolution (the robot camera became 1280 x 720,
    fx 690, on 2026-11-27). Without camera_info the pixels are used as they
    are.
    """
    s = fx_ref / fx_actual if fx_actual else 1.0
    return (cx - width / 2.0) * s, int(round(width * s))


def _stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class _Stateless:
    """A detector function with nothing to load (sphere, colour)."""

    loaded = True

    def __init__(self, fn, params) -> None:
        self.fn, self.params = fn, params

    def load(self) -> None:
        pass

    def unload(self) -> None:
        pass

    def detect(self, bgr, previous):
        return self.fn(bgr, self.params, previous)


class AlignNode(Node):
    """Launch alignment node."""

    def __init__(self) -> None:
        """Declare parameters, build core objects, wire topics and timers."""
        super().__init__('align_node')
        for name, ptype in PARAMS.items():
            self.declare_parameter(name, ptype)
        v = {n: self.get_parameter(n).value for n in PARAMS}
        self.v = v
        if v['image_transport'] not in ('raw', 'compressed'):
            raise ValueError("image_transport must be 'raw' or 'compressed'")
        if v['control_rate_hz'] < 10.0:
            raise ValueError('control_rate_hz must be at least 10 (contract)')
        if v['status_rate_hz'] < 1.0:
            raise ValueError('status_rate_hz must be at least 1 (contract)')

        backend = v['detector_backend']
        sp = sphere.SphereParams(**self._group(v, 'sphere.'))
        sp.validate()
        # The YOLO model is compiled on entering STATE_LAUNCH_ALIGN and
        # released on leaving it (plan P1-Y); the others hold no model.
        self._lazy = backend == 'yolo'
        self._load_failed = False
        if backend == 'sphere':
            self._detector = _Stateless(sphere.detect, sp)
        elif backend == 'colour':
            bp = self._group(v, 'balloon.')
            hue = bp.pop('hue_ranges')
            self._detector = _Stateless(
                balloon.detect, balloon.BalloonParams.from_flat(hue, **bp))
        elif backend == 'yolo':
            yp = self._group(v, 'yolo.')
            model = yp.pop('model')
            if not os.path.isabs(model):
                model = os.path.join(
                    get_package_share_directory('lite3_launch_seq'),
                    'models', model)
            self._detector = ball_yolo.BallYolo(
                ball_yolo.BallYoloParams(model_dir=model, **yp), sp)
        else:
            raise ValueError(
                "detector_backend must be 'sphere', 'yolo' or 'colour'")
        self.aligner = al.Aligner(al.AlignerParams(
            kp=v['kp'], max_w=v['max_w'], min_w=v['min_w'],
            tolerance_px=v['tolerance_px'], hold_s=v['hold_s'],
            detection_timeout_s=v['detection_timeout_s'],
            min_confidence=v['min_confidence'],
            max_align_s=v['max_align_s'], max_yaw_deg=v['max_yaw_deg'],
            yaw_margin_deg=v['yaw_margin_deg'],
            zero_burst_s=v['zero_burst_s'], near_px=v['near_px'],
            pulse_w=v['pulse_w'], pulse_gain=v['pulse_gain'],
            pulse_max_s=v['pulse_max_s'], settle_s=v['settle_s'],
            fx_px=v['camera_fx_px']))
        if v['heading_source'] == 'orientation':
            self.heading = OrientationHeading()
        elif v['heading_source'] == 'gyro':
            self.heading = GyroHeading(v['gyro_bias_z'], v['gyro_max_dt_s'])
        else:
            raise ValueError("heading_source must be 'orientation' or 'gyro'")

        self._lock = threading.Lock()
        self._in_align = False
        self._frame = None            # (msg, received_s), newest only
        self._frame_rx_s: Optional[float] = None
        self._imu_rx_s: Optional[float] = None
        self._obs: Optional[al.Observation] = None
        self._det: Optional[balloon.Detection] = None
        self._det_stamp = None
        self._last_bgr = None
        self._last_status: Optional[int] = None
        self._last_status_pub_s = -math.inf
        self._last_out: Optional[al.StepOutput] = None

        sensors = MutuallyExclusiveCallbackGroup()
        detect = MutuallyExclusiveCallbackGroup()
        control = MutuallyExclusiveCallbackGroup()

        self.create_subscription(
            MissionState, v['mission_state_topic'], self._on_state,
            contract_qos.MISSION_STATE, callback_group=control)
        # The camera is subscribed only in STATE_LAUNCH_ALIGN: the robot's
        # images cross the link from the motion board, and a raw 640 x 480
        # stream starved the IMU and odometry there (robot, 2026-11-26).
        if v['image_transport'] == 'compressed':
            self._image_type = CompressedImage
            self._image_topic = v['image_topic'] + '/compressed'
        else:
            self._image_type = Image
            self._image_topic = v['image_topic']
        self._image_sub = None
        self._info_sub = None
        self._fx_actual: Optional[float] = None   # from camera_info
        self.create_subscription(Imu, v['imu_topic'], self._on_imu,
                                 qos_profile_sensor_data,
                                 callback_group=sensors)

        self.pub_cmd = self.create_publisher(
            Twist, v['cmd_vel_topic'], contract_qos.LAUNCH_CMD_VEL)
        self.pub_status = self.create_publisher(
            LaunchStatus, v['status_topic'], contract_qos.LAUNCH_STATUS)
        self.pub_debug = self.create_publisher(
            CompressedImage, v['debug_image_topic'], qos_profile_sensor_data)

        self.create_timer(1.0 / v['control_rate_hz'], self._control,
                          callback_group=control)
        self.create_timer(1.0 / v['detect_rate_hz'], self._detect,
                          callback_group=detect)
        if v['debug_rate_hz'] > 0.0:
            self.create_timer(1.0 / v['debug_rate_hz'], self._debug,
                              callback_group=detect)
        self._publish_status(self.aligner.step(self._now(), False, None, None))
        self.get_logger().info('align_node ready')

    @staticmethod
    def _group(v: dict, prefix: str) -> dict:
        return {k[len(prefix):]: val for k, val in v.items()
                if k.startswith(prefix)}

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # Inputs

    def _on_state(self, msg: MissionState) -> None:
        in_align = msg.state == MissionState.STATE_LAUNCH_ALIGN
        with self._lock:
            if in_align and not self._in_align:
                self.heading.reset()
                self._obs = None
                self._det = None
                self._det_stamp = None
                self._frame = None
                self._frame_rx_s = None
                self._subscribe_camera()
                self.get_logger().info('entered STATE_LAUNCH_ALIGN')
            elif self._in_align and not in_align:
                self._unsubscribe_camera()
                self._frame = None
                self._frame_rx_s = None
                self._last_bgr = None
                self.get_logger().info('left STATE_LAUNCH_ALIGN')
            self._in_align = in_align

    def _subscribe_camera(self) -> None:
        # A fresh group per subscription: rclpy can still hold a frame for a
        # destroyed subscription, and taking it fails after the group was
        # marked busy. Only this group is then lost, never the IMU's.
        if self._image_sub is None:
            self._image_sub = self.create_subscription(
                self._image_type, self._image_topic, self._on_image,
                qos_profile_sensor_data,
                callback_group=MutuallyExclusiveCallbackGroup())
        if self._info_sub is None:
            self._info_sub = self.create_subscription(
                CameraInfo, self.v['camera_info_topic'], self._on_info,
                qos_profile_sensor_data,
                callback_group=MutuallyExclusiveCallbackGroup())

    def _unsubscribe_camera(self) -> None:
        if self._image_sub is not None:
            self.destroy_subscription(self._image_sub)
            self._image_sub = None
        if self._info_sub is not None:
            self.destroy_subscription(self._info_sub)
            self._info_sub = None

    def _on_info(self, msg: CameraInfo) -> None:
        fx = float(msg.k[0])
        if fx > 0.0:
            with self._lock:
                if self._fx_actual != fx:
                    self.get_logger().info(
                        'camera fx %.1f px at %d x %d'
                        % (fx, msg.width, msg.height))
                self._fx_actual = fx

    def _on_image(self, msg) -> None:
        now = self._now()
        with self._lock:
            if not self._in_align:
                return
            self._frame = (msg, now)
            self._frame_rx_s = now

    def _on_imu(self, msg: Imu) -> None:
        now = self._now()
        t = _stamp_s(msg.header.stamp) or now
        with self._lock:
            self._imu_rx_s = now
            if not self._in_align:
                return
            if isinstance(self.heading, OrientationHeading):
                q = msg.orientation
                self.heading.add(q.x, q.y, q.z, q.w)
            else:
                self.heading.add(t, msg.angular_velocity.z)

    # Detection (own callback group, so it never delays the control timer)

    def _detect(self) -> None:
        with self._lock:
            in_align = self._in_align
            frame = self._frame
        if not in_align:
            self._load_failed = False
            if self._lazy and self._detector.loaded:
                self._detector.unload()
                self.get_logger().info('detector model released')
            return
        if not self._detector.loaded:
            if self._load_failed:
                return
            t0 = time.monotonic()
            try:
                self._detector.load()
            except Exception as e:  # any load failure: no detections
                self._load_failed = True
                self.get_logger().error(f'detector model failed to load: {e}')
                return
            self.get_logger().info('detector model loaded in %.2f s'
                                   % (time.monotonic() - t0))
        if frame is None:
            return
        with self._lock:
            if self._frame is None:
                return
            msg, rx = self._frame
            self._frame = None
            previous = None if self._det is None \
                else (self._det.cx, self._det.cy)
        try:
            if isinstance(msg, CompressedImage):
                bgr = images.decode_compressed(bytes(msg.data))
            else:
                bgr = images.decode_raw(bytes(msg.data), msg.width,
                                        msg.height, msg.step, msg.encoding)
        except images.ImageDecodeError as e:
            self.get_logger().warning(f'image dropped: {e}',
                                      throttle_duration_sec=5.0)
            return
        det = self._detector.detect(bgr, previous)
        width = bgr.shape[1]
        with self._lock:
            fx = self._fx_actual
        err, width_ref = to_reference(det.cx if det is not None else 0.0,
                                      width, fx, self.v['camera_fx_px'])
        with self._lock:
            if not self._in_align:
                return
            self._last_bgr = bgr
            self._det = det
            if det is not None:
                self._det_stamp = msg.header.stamp
                self._obs = al.Observation(
                    received_s=rx, error_px=err,
                    confidence=det.confidence, image_width=width_ref)

    # Control

    def _control(self) -> None:
        now = self._now()
        timeout = self.v['input_timeout_s']
        with self._lock:
            in_align = self._in_align
            obs = self._obs
            yaw = self.heading.yaw
            inputs_ok = (
                self._frame_rx_s is not None
                and now - self._frame_rx_s <= timeout
                and self._imu_rx_s is not None
                and now - self._imu_rx_s <= timeout)
        out = self.aligner.step(now, in_align, obs, yaw, inputs_ok)
        if out.publish_cmd:
            cmd = Twist()
            cmd.angular.z = float(out.angular_z)
            self.pub_cmd.publish(cmd)
        changed = out.status != self._last_status
        period = 1.0 / self.v['status_rate_hz']
        if changed or (out.status != al.IDLE
                       and now - self._last_status_pub_s >= period):
            self._publish_status(out)
            if changed:
                self.get_logger().info(
                    f'status {al.STATUS_NAMES[out.status]}: {out.reason}')
        self._last_out = out

    def _publish_status(self, out: al.StepOutput) -> None:
        msg = LaunchStatus()
        with self._lock:
            stamp = self._det_stamp
        if stamp is not None and out.status != al.IDLE:
            msg.header.stamp = stamp
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = out.status
        msg.error_px = float(out.error_px)
        msg.confidence = float(out.confidence)
        msg.reason = out.reason
        self.pub_status.publish(msg)
        self._last_status = out.status
        self._last_status_pub_s = self._now()

    # Debug image for the laptop

    def _debug(self) -> None:
        with self._lock:
            bgr, det, out = self._last_bgr, self._det, self._last_out
            in_align = self._in_align
        if not in_align or bgr is None or out is None:
            return
        text = '%s err=%s w=%.2f' % (
            al.STATUS_NAMES[out.status],
            'nan' if math.isnan(out.error_px) else '%+.0f' % out.error_px,
            out.angular_z)
        img = balloon.draw_overlay(bgr, det, text)
        img = images.downscale_to_width(img, self.v['debug_width_px'])
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.format = 'jpeg'
        # array.array: rclpy copies bytes element by element.
        msg.data = array.array(
            'B', images.encode_jpeg(img, self.v['debug_jpeg_quality']))
        self.pub_debug.publish(msg)


def main(args=None) -> None:
    """Run align_node with a multi-threaded executor."""
    rclpy.init(args=args)
    node = AlignNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        while rclpy.ok():
            try:
                executor.spin()
            except InvalidHandle:
                # A frame queued for the camera subscription destroyed on
                # leaving STATE_LAUNCH_ALIGN (see _subscribe_camera).
                continue
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
