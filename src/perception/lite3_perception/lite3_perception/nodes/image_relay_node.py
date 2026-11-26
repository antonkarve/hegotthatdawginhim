"""
image_relay node (SPEC_PERCEPTION.md section 6.7).

Runs on the NUC with compute:=workstation (6.8). Sends the workstation
detector only the frames it will process: each camera is rate-gated like
the detector (its rates, the reduced side rate on stairs and terrain, the
front fallback rate while a side camera is lost), decoded, optionally
downscaled to relay_max_width and JPEG-encoded, and published on
<relay_topic_prefix>/<camera>/compressed with the source header. A front
JPEG that needs no downscale is forwarded as it is.

At start-up it reads the detector's read-only build_commit parameter and
raises an alert if it differs from its own or cannot be read in
commit_check_timeout_s: both machines must run the same commit.
"""

import threading
import time
from typing import Dict, Optional

from lite3_interfaces.msg import MissionState
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from lite3_perception import contract_qos
from lite3_perception.camera_io import subscribe_image
from lite3_perception.core.camera_health import fallback_rate, FrameWatch
from lite3_perception.core.detection import LatestSlots, RateGate
from lite3_perception.core.images import (
    decode_compressed, decode_raw, downscale_to_width, encode_jpeg,
    ImageDecodeError)
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, DOUBLE_ARRAY, INTEGER, STRING, STRING_ARRAY, declare_cameras,
    declare_typed)

REDUCED_RATE_STATES = (MissionState.STATE_ON_STAIRS,
                       MissionState.STATE_ON_TERRAIN)
# Nothing scores after the run, and launch_seq needs the CPU (IMU rate).
IDLE_STATES = (MissionState.STATE_LAUNCH_ALIGN,)
RELAY_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
WORKER_POLL_S = 0.5
HEALTH_PERIOD_S = 0.5


def relay_jpeg(msg, max_width: int, quality: int) -> Optional[bytes]:
    """
    Return the JPEG to send for one image message, or None to forward it.

    A compressed JPEG that needs no downscale is forwarded unchanged.
    """
    if isinstance(msg, CompressedImage):
        if max_width <= 0 and 'jpeg' in msg.format.lower():
            return None
        img = decode_compressed(bytes(msg.data))
    else:
        img = decode_raw(bytes(msg.data), msg.width, msg.height, msg.step,
                         msg.encoding)
    if max_width > 0:
        img = downscale_to_width(img, max_width)
    return encode_jpeg(img, quality)


class ImageRelayNode(Node):
    """Rate-gated, compressed camera frames for a remote detector."""

    def __init__(self) -> None:
        super().__init__('image_relay')
        self._closing = False
        p = self._params = declare_typed(self, {
            'relay_topic_prefix': STRING,
            'mission_state_topic': STRING,
            'alerts_topic': STRING,
            'reduced_rate_cameras': STRING_ARRAY,
            'side_rate_reduced_hz': DOUBLE,
            'fallback_camera': STRING,
            'fallback_watch_cameras': STRING_ARRAY,
            'fallback_rate_hz': DOUBLE_ARRAY,
            'camera_lost_s': DOUBLE,
            'camera_startup_s': DOUBLE,
            'relay_max_width': INTEGER,
            'relay_jpeg_quality': INTEGER,
            'detector_node': STRING,
            'commit_check_timeout_s': DOUBLE,
            'stats_log_period_s': DOUBLE,
        })
        self.declare_parameter('build_commit', 'unknown',
                               ParameterDescriptor(read_only=True))
        self._commit = self.get_parameter('build_commit').value
        self._cameras = {c.name: c for c in declare_cameras(self)}
        self._gates = {n: RateGate(c.detector_rate_hz)
                       for n, c in self._cameras.items()}
        self._reduced = False
        self._idle = False
        self._watch = FrameWatch(p['fallback_watch_cameras'],
                                 p['camera_lost_s'], p['camera_startup_s'],
                                 time.monotonic())
        self._lost = frozenset()
        self._slots = LatestSlots()
        self._lock = threading.Lock()
        self._sent: Dict[str, int] = {n: 0 for n in self._cameras}
        self._bytes: Dict[str, int] = {n: 0 for n in self._cameras}
        self._encode_s: Dict[str, float] = {n: 0.0 for n in self._cameras}

        prefix = p['relay_topic_prefix']
        self._pubs = {n: self.create_publisher(
            CompressedImage, f'{prefix}/{n}/compressed', RELAY_QOS)
            for n in self._cameras}
        self._alerts = self.create_publisher(String, p['alerts_topic'],
                                             contract_qos.ALERTS)
        self._subs = [subscribe_image(self, c, self._image_callback(n))
                      for n, c in self._cameras.items()]
        self.create_subscription(MissionState, p['mission_state_topic'],
                                 self._on_mission_state,
                                 contract_qos.MISSION_STATE)
        self.create_timer(p['stats_log_period_s'], self._log_stats)
        if p['fallback_camera']:
            self.create_timer(HEALTH_PERIOD_S, self._on_health)

        self._commit_client = self.create_client(
            GetParameters, f'{p["detector_node"]}/get_parameters')
        self._commit_deadline = time.monotonic() + \
            p['commit_check_timeout_s']
        self._commit_done = False
        self._commit_timer = self.create_timer(1.0, self._check_commit)

        self._worker = threading.Thread(target=self._work, daemon=True,
                                        name='image_relay_worker')
        self._worker.start()
        self.get_logger().info(
            f'image_relay started (commit {self._commit}): '
            + ', '.join(f'{n} {c.detector_rate_hz:g} Hz'
                        for n, c in self._cameras.items())
            + f'; max width {p["relay_max_width"] or "full"}, JPEG '
            f'{p["relay_jpeg_quality"]}')

    def _alert(self, text: str) -> None:
        self.get_logger().error(text)
        self._alerts.publish(String(data=f'image_relay: {text}'))

    def _check_commit(self) -> None:
        if self._commit_done:
            return
        if self._commit_client.service_is_ready():
            self._commit_done = True
            fut = self._commit_client.call_async(
                GetParameters.Request(names=['build_commit']))
            fut.add_done_callback(self._on_commit)
        elif time.monotonic() > self._commit_deadline:
            self._commit_done = True
            self._alert(f'cannot read the detector\'s build_commit within '
                        f'{self._params["commit_check_timeout_s"]:g} s')

    def _on_commit(self, fut) -> None:
        try:
            remote = fut.result().values[0].string_value
        except Exception as e:  # any failure is the same alert
            self._alert(f'cannot read the detector\'s build_commit: '
                        f'{type(e).__name__}')
            return
        if remote != self._commit:
            self._alert(f'commit mismatch: relay {self._commit}, detector '
                        f'{remote}')
        else:
            self.get_logger().info(f'detector runs the same commit '
                                   f'({remote})')

    def _image_callback(self, camera: str):
        def cb(msg) -> None:
            self._watch.seen(camera, time.monotonic())
            if self._idle:
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self._gates[camera].offer(stamp):
                self._slots.put(camera, stamp, msg)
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
            self._gates[name].set_rate(
                self._params['side_rate_reduced_hz'] if reduced
                else self._cameras[name].detector_rate_hz)

    def _on_health(self) -> None:
        lost = self._watch.lost(time.monotonic())
        if lost == self._lost:
            return
        self._lost = lost
        p = self._params
        name = p['fallback_camera']
        self._gates[name].set_rate(fallback_rate(
            self._cameras[name].detector_rate_hz, p['fallback_rate_hz'],
            len(lost)))

    def _log_stats(self) -> None:
        with self._lock:
            sent, nbytes, enc = (dict(self._sent), dict(self._bytes),
                                 dict(self._encode_s))
            for n in self._cameras:
                self._sent[n] = self._bytes[n] = 0
                self._encode_s[n] = 0.0
        period = self._params['stats_log_period_s']
        parts = [f'{n} {sent[n] / period:.1f} Hz '
                 f'{nbytes[n] / period / 1e3:.0f} kB/s '
                 f'{1000 * enc[n] / sent[n] if sent[n] else 0:.0f} ms'
                 for n in self._cameras]
        total = sum(nbytes.values()) / period / 1e6
        self.get_logger().info('image_relay: ' + ', '.join(parts)
                               + f'; total {total:.2f} MB/s')

    def _work(self) -> None:
        p = self._params
        while True:
            taken = self._slots.take(WORKER_POLL_S)
            if taken is None:
                if self._closing:
                    return
                continue
            camera, msg = taken
            t0 = time.monotonic()
            try:
                jpeg = relay_jpeg(msg, p['relay_max_width'],
                                  p['relay_jpeg_quality'])
            except ImageDecodeError as e:
                self.get_logger().error(f'{camera}: {e}',
                                        throttle_duration_sec=5.0)
                continue
            out = msg if jpeg is None else CompressedImage(
                header=msg.header, format='jpeg', data=jpeg)
            self._pubs[camera].publish(out)
            with self._lock:
                self._sent[camera] += 1
                self._bytes[camera] += len(out.data)
                self._encode_s[camera] += time.monotonic() - t0

    def destroy_node(self) -> None:
        """Stop the worker, then the node."""
        self._closing = True
        self._worker.join(timeout=2.0)
        super().destroy_node()


def main(args=None) -> None:
    """Run the node."""
    run(ImageRelayNode, args)


if __name__ == '__main__':
    main()
