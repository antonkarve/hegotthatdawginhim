"""
QR reader node (SPEC_PERCEPTION.md section 6.3).

Two paths, one worker thread:
  - full-frame scan (main path): each camera in scan_cameras is gated on
    image stamps at its scan rate and decoded whole; one pending frame per
    camera, newest wins; paused during ON_STAIRS and ON_TERRAIN;
  - crop path: a qr_code detection is matched by stamp to its frame in a
    buffer and decoded in its box, upscaled once if needed; crops go first,
    and continue in every mission state.

The buffer keeps only the frames the detector will process: the same
RateGate at the same rates (cameras.yaml, and the detector's reduced side
rate) runs on the same stamps, so a few frames per camera are held instead
of every raw frame. A detection whose frame is not in the buffer is dropped
and counted.
"""

import threading
import time
from collections import deque
from typing import Dict

from lite3_interfaces.msg import MissionState
from lite3_perception_interfaces.msg import QrDecode
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header
from vision_msgs.msg import (
    BoundingBox2D, Detection2D, Detection2DArray, ObjectHypothesisWithPose)

from lite3_perception import contract_qos, internal_qos
from lite3_perception.camera_io import subscribe_image
from lite3_perception.core.latency import LatencyStats
from lite3_perception.core.camera_health import fallback_rate, FrameWatch
from lite3_perception.core.detection import LatestSlots, RateGate
from lite3_perception.core.frames import StampBuffer
from lite3_perception.core.images import (
    decode_compressed, decode_raw, ImageDecodeError)
from lite3_perception.core.qr_decode import decode, decode_crop, QrResult
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, INTEGER, STRING, STRING_ARRAY,
    declare_cameras, declare_typed)

PAUSE_STATES = (MissionState.STATE_ON_STAIRS, MissionState.STATE_ON_TERRAIN,
                MissionState.STATE_LAUNCH_ALIGN)
# Nothing scores after the run, and launch_seq needs the CPU (IMU rate).
IDLE_STATES = (MissionState.STATE_LAUNCH_ALIGN,)
WORKER_POLL_S = 0.2
HEALTH_PERIOD_S = 0.5
STAT_KEYS = ('scanned', 'scan_decodes', 'scan_ms',
             'undecoded_finds', 'crops', 'crop_decodes', 'crop_upscaled',
             'crop_ms', 'crops_dropped', 'no_frame')


def _stamp_s(header: Header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _image(msg):
    if isinstance(msg, CompressedImage):
        return decode_compressed(bytes(msg.data))
    return decode_raw(bytes(msg.data), msg.width, msg.height, msg.step,
                      msg.encoding)


def _overlaps(a, b) -> bool:
    return (abs(a[0] - b[0]) * 2 < a[2] + b[2]
            and abs(a[1] - b[1]) * 2 < a[3] + b[3])


class QrReaderNode(Node):
    """Find and decode QR codes on every camera."""

    def __init__(self, **kwargs) -> None:
        """Declare parameters, wire topics, start the worker."""
        super().__init__('qr_reader', **kwargs)
        p = self._params = declare_typed(self, {
            'detections_topic_prefix': STRING,
            'qr_topic': STRING,
            'qr_boxes_topic_prefix': STRING,
            'qr_class_prefix': STRING,
            'mission_state_topic': STRING,
            'qr_class': STRING,
            'scan_cameras': STRING_ARRAY,
            'scan_rate_hz': DOUBLE_ARRAY,
            'crop_margin': DOUBLE,
            'crop_upscale': DOUBLE,
            'crop_queue': INTEGER,
            'min_box_px': INTEGER,
            'image_buffer_s': DOUBLE,
            'detector_reduced_rate_cameras': STRING_ARRAY,
            'detector_side_rate_reduced_hz': DOUBLE,
            'fallback_camera': STRING,
            'fallback_watch_cameras': STRING_ARRAY,
            'fallback_scan_rate_hz': DOUBLE_ARRAY,
            'detector_fallback_rate_hz': DOUBLE_ARRAY,
            'camera_lost_s': DOUBLE,
            'camera_startup_s': DOUBLE,
            'count_undecoded': BOOL,
            'stats_log_period_s': DOUBLE,
        })
        self._cameras = {c.name: c for c in declare_cameras(self)}
        scan = list(p['scan_cameras'])
        rates = list(p['scan_rate_hz'])
        if len(scan) != len(rates) or set(scan) - set(self._cameras):
            self.get_logger().fatal(
                'scan_cameras must name known cameras, one scan_rate_hz each')
            raise SystemExit(1)
        fallback, watched = p['fallback_camera'], p['fallback_watch_cameras']
        if (fallback and fallback not in self._cameras) or \
                set(watched) - set(self._cameras) or fallback in watched:
            self.get_logger().fatal(
                'fallback_camera and fallback_watch_cameras must name known '
                'cameras, and the fallback camera must not be watched')
            raise SystemExit(1)
        self._base_scan = dict(zip(scan, rates))
        self._scan_gates = {c: RateGate(r) for c, r in zip(scan, rates)}
        self._watch = FrameWatch(watched, p['camera_lost_s'],
                                 p['camera_startup_s'], time.monotonic())
        self._lost = frozenset()
        self._buffer_gates = {n: RateGate(c.detector_rate_hz)
                              for n, c in self._cameras.items()}
        self._buffer = StampBuffer(p['image_buffer_s'])
        self._slots = LatestSlots()
        self._crops = deque()
        self._latency = LatencyStats()
        self._cond = threading.Condition()
        self._paused = False
        self._idle = False
        self._closing = False
        # Boxes decoded by the scan, per (camera, stamp), to skip crops.
        self._scan_boxes: Dict = {}
        self._stats_lock = threading.Lock()
        self._stats = {n: dict.fromkeys(STAT_KEYS, 0) for n in self._cameras}

        self._qr_pub = self.create_publisher(
            QrDecode, p['qr_topic'], internal_qos.INTERNAL)
        # Each decode also as a detection for lidar_fusion to place, so the
        # reporter knows which cell the code is in (M03, booklet v6.4).
        self._box_pubs = {
            name: self.create_publisher(
                Detection2DArray, f'{p["qr_boxes_topic_prefix"]}/{name}',
                internal_qos.INTERNAL)
            for name in self._cameras} if p['qr_boxes_topic_prefix'] else {}
        prefix = p['detections_topic_prefix']
        self._detection_subs = [
            self.create_subscription(
                Detection2DArray, f'{prefix}/{name}',
                self._detections_callback(name), internal_qos.INTERNAL)
            for name in self._cameras]
        self._image_subs = [
            subscribe_image(self, cam, self._image_callback(name))
            for name, cam in self._cameras.items()]
        self.create_subscription(
            MissionState, p['mission_state_topic'], self._on_mission_state,
            contract_qos.MISSION_STATE)
        self.create_timer(p['stats_log_period_s'], self._log_stats)
        if fallback:
            self.create_timer(HEALTH_PERIOD_S, self._on_health)
        self._worker = threading.Thread(target=self._work,
                                        name='qr_worker', daemon=True)
        self._worker.start()
        self.get_logger().info(
            'qr_reader started: scan ' + ', '.join(
                f'{c} {r:g} Hz' for c, r in zip(scan, rates)))

    # Inputs (executor thread) ----------------------------------------------

    def _image_callback(self, camera: str):
        def cb(msg) -> None:
            self._watch.seen(camera, time.monotonic())
            if self._idle:
                return
            stamp = _stamp_s(msg.header)
            if self._buffer_gates[camera].offer(stamp):
                self._buffer.put(camera, stamp, msg)
            gate = self._scan_gates.get(camera)
            if gate is not None and not self._paused and gate.offer(stamp):
                self._slots.put(camera, stamp, msg)
        return cb

    def _detections_callback(self, camera: str):
        def cb(msg: Detection2DArray) -> None:
            self._latency.add(self.get_clock().now().nanoseconds * 1e-9,
                              _stamp_s(msg.header))
            qr = self._params['qr_class']
            boxes = [(d.bbox.center.position.x, d.bbox.center.position.y,
                      d.bbox.size_x, d.bbox.size_y) for d in msg.detections
                     if d.results and d.results[0].hypothesis.class_id == qr]
            if not boxes:
                return
            stamp = _stamp_s(msg.header)
            frame = self._buffer.get(camera, stamp)
            if frame is None:
                self._count(camera, 'no_frame', len(boxes))
                return
            with self._cond:
                for box in boxes:
                    if len(self._crops) >= self._params['crop_queue']:
                        self._crops.popleft()
                        self._count(camera, 'crops_dropped')
                    self._crops.append((camera, stamp, frame, box))
                self._cond.notify()
            self._slots.wake()
        return cb

    def _on_mission_state(self, msg: MissionState) -> None:
        self._idle = msg.state in IDLE_STATES
        paused = msg.state in PAUSE_STATES
        if paused == self._paused:
            return
        self._paused = paused
        p = self._params
        for name in p['detector_reduced_rate_cameras']:
            if name in self._buffer_gates:
                self._buffer_gates[name].set_rate(
                    p['detector_side_rate_reduced_hz'] if paused
                    else self._cameras[name].detector_rate_hz)
        if paused:
            self._slots.clear()
        self.get_logger().info('QR scan paused' if paused
                               else 'QR scan resumed')

    def _on_health(self) -> None:
        lost = self._watch.lost(time.monotonic())
        if lost == self._lost:
            return
        self._lost = lost
        p = self._params
        name = p['fallback_camera']
        # The buffer keeps the frames the detector will process, so it
        # follows the detector's fallback rate.
        self._buffer_gates[name].set_rate(fallback_rate(
            self._cameras[name].detector_rate_hz,
            p['detector_fallback_rate_hz'], len(lost)))
        if name not in self._scan_gates:
            return
        rate = fallback_rate(self._base_scan[name],
                             p['fallback_scan_rate_hz'], len(lost))
        self._scan_gates[name].set_rate(rate)
        self.get_logger().warn(
            f'no frames from {", ".join(sorted(lost))}: {name} scan at '
            f'{rate:g} Hz' if lost else f'all watched cameras sending: '
            f'{name} scan at {rate:g} Hz')

    def fallback_state(self):
        """Lost watched cameras and the fallback scan rate (tests)."""
        gate = self._scan_gates.get(self._params['fallback_camera'])
        return self._lost, gate.rate_hz if gate else None

    # Worker ----------------------------------------------------------------

    def _work(self) -> None:
        while not self._closing:
            with self._cond:
                crop = self._crops.popleft() if self._crops else None
            if crop is not None:
                self._do_crop(*crop)
                continue
            taken = self._slots.take(WORKER_POLL_S)
            if taken is None:
                continue
            camera, msg = taken
            if self._paused:
                continue
            self._do_scan(camera, msg)

    def _do_scan(self, camera: str, msg) -> None:
        try:
            img = _image(msg)
        except ImageDecodeError as e:
            self.get_logger().warn(f'{camera}: {e}',
                                   throttle_duration_sec=10.0)
            return
        t0 = time.perf_counter()
        found = decode(img, self._params['count_undecoded'])
        ms = 1000.0 * (time.perf_counter() - t0)
        stamp = _stamp_s(msg.header)
        with self._stats_lock:
            s = self._stats[camera]
            s['scanned'] += 1
            s['scan_ms'] += ms
            s['scan_decodes'] += len(found.results)
            s['undecoded_finds'] += found.undecoded
        if found.results:
            self._scan_boxes[(camera, stamp)] = [r.bbox for r in
                                                 found.results]
            if len(self._scan_boxes) > 64:
                self._scan_boxes.pop(next(iter(self._scan_boxes)))
        for r in found.results:
            self._publish(camera, msg.header, r)

    def _do_crop(self, camera: str, stamp: float, msg, box) -> None:
        done = self._scan_boxes.get((camera, stamp), ())
        if any(_overlaps(box, b) for b in done):
            return
        try:
            img = _image(msg)
        except ImageDecodeError:
            return
        t0 = time.perf_counter()
        results, upscaled = decode_crop(img, box, self._params['crop_margin'],
                                        self._params['crop_upscale'])
        ms = 1000.0 * (time.perf_counter() - t0)
        with self._stats_lock:
            s = self._stats[camera]
            s['crops'] += 1
            s['crop_ms'] += ms
            s['crop_decodes'] += len(results)
            s['crop_upscaled'] += int(upscaled)
        for r in results:
            self._publish(camera, msg.header, r)

    # Output ----------------------------------------------------------------

    def _publish(self, camera: str, header: Header, r: QrResult) -> None:
        cx, cy, w, h = r.bbox
        box = BoundingBox2D()
        box.center.position.x, box.center.position.y = cx, cy
        box.size_x, box.size_y = w, h
        self._qr_pub.publish(QrDecode(header=header, camera=camera,
                                      text=r.text, bbox=box))
        pub = self._box_pubs.get(camera)
        if pub is not None:
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = self._params['qr_class_prefix'] + \
                r.text
            hyp.hypothesis.score = 1.0
            pub.publish(Detection2DArray(header=header, detections=[
                Detection2D(header=header, bbox=box, results=[hyp])]))

    def _count(self, camera: str, key: str, n: int = 1) -> None:
        with self._stats_lock:
            self._stats[camera][key] += n

    def stats(self) -> Dict[str, Dict[str, float]]:
        """Copy of the counters since the last stats log (for tests)."""
        with self._stats_lock:
            return {c: dict(s) for c, s in self._stats.items()}

    def _log_stats(self) -> None:
        with self._stats_lock:
            stats = {c: dict(s) for c, s in self._stats.items()}
            for s in self._stats.values():
                for k in s:
                    s[k] = 0
        replaced = dict(self._slots.replaced)
        self._slots.replaced.clear()
        period = self._params['stats_log_period_s']
        parts = []
        for camera, s in stats.items():
            scan_ms = s['scan_ms'] / s['scanned'] if s['scanned'] else 0.0
            crop_ms = s['crop_ms'] / s['crops'] if s['crops'] else 0.0
            parts.append(
                f'{camera}: scan {s["scanned"] / period:.2f} Hz '
                f'{scan_ms:.1f} ms, {s["scan_decodes"]} decodes, '
                f'{s["undecoded_finds"]} undecoded finds, '
                f'{replaced.get(camera, 0)} replaced; crops {s["crops"]} '
                f'({s["crop_upscaled"]} upscaled) {crop_ms:.1f} ms, '
                f'{s["crop_decodes"]} decodes, {s["crops_dropped"]} dropped, '
                f'{s["no_frame"]} without frame')
        self.get_logger().info('qr_reader: ' + '; '.join(parts) + '; '
                               + self._latency.text())

    def destroy_node(self) -> None:
        """Stop the worker."""
        self._closing = True
        self._slots.close()
        self._worker.join(timeout=2.0)
        super().destroy_node()


def main(args=None) -> None:
    """Run the QR reader node."""
    run(QrReaderNode, args)


if __name__ == '__main__':
    main()
