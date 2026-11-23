"""
Side-camera supervisor node (SPEC_PERCEPTION.md section 5).

Runs one v4l2_camera_node per side as a child process, with the settings
from side_cameras.yaml, and restarts a driver whose camera_info stops
(core/camera_supervision.py). A device that cannot be opened is checked
again every device_retry_s, and the driver starts when it opens. Every
change is logged and published on the alerts topic.
"""

import ctypes
import os
import signal
import subprocess
import tempfile
import time
from typing import Dict, Optional

from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
import yaml

from lite3_perception import contract_qos
from lite3_perception.core.camera_supervision import (
    Action, DriverWatch, Event)
from lite3_perception.core.side_cameras import (
    load_side_cameras, node_specs, SideCameraNode)
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, DOUBLE_ARRAY, STRING, STRING_ARRAY, declare_typed)

PR_SET_PDEATHSIG = 1


def _die_with_parent() -> None:
    # The driver must not outlive a supervisor that is killed outright.
    try:
        libc = ctypes.CDLL('libc.so.6', use_errno=True)
        libc.prctl(PR_SET_PDEATHSIG, signal.SIGTERM)
    except OSError:
        pass


def device_opens(path: str) -> Optional[str]:
    """Return None if the device opens read-write, else the error text."""
    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    except OSError as e:
        return e.strerror or type(e).__name__
    os.close(fd)
    return None


class _Driver:
    """One supervised driver: its settings, process and watch."""

    def __init__(self, spec: SideCameraNode, watch: DriverWatch,
                 params_path: str) -> None:
        self.spec = spec
        self.watch = watch
        self.params_path = params_path
        self.proc: Optional[subprocess.Popen] = None
        self.last_frame: Optional[float] = None

    @property
    def device(self) -> str:
        return self.spec.parameters['video_device']

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None


class SideCameraSupervisorNode(Node):
    """Start, watch and restart the side-camera drivers."""

    def __init__(self, **kwargs) -> None:
        """Read the driver settings, write their parameter files, start."""
        super().__init__('side_camera_supervisor', **kwargs)
        p = self._params = declare_typed(self, {
            'side_cameras_path': STRING,
            'left_device': STRING,
            'right_device': STRING,
            'sides': STRING_ARRAY,
            'driver_executable': STRING,
            'alerts_topic': STRING,
            'check_period_s': DOUBLE,
            'startup_s': DOUBLE,
            'stale_s': DOUBLE,
            'kill_timeout_s': DOUBLE,
            'backoff_s': DOUBLE_ARRAY,
            'device_retry_s': DOUBLE,
            'status_log_period_s': DOUBLE,
        })
        config = load_side_cameras(p['side_cameras_path'])
        specs = node_specs(config, {'left': p['left_device'],
                                    'right': p['right_device']})
        unknown = set(p['sides']) - {s.side for s in specs}
        if unknown or not p['sides']:
            self.get_logger().fatal(
                f'sides must name left and/or right, got {p["sides"]}')
            raise SystemExit(1)
        self._exe = p['driver_executable'] or os.path.join(
            get_package_prefix('v4l2_camera'), 'lib', 'v4l2_camera',
            'v4l2_camera_node')
        self._tmp = tempfile.mkdtemp(prefix='side_cameras_')
        self._closing = False
        self._alerts_pub = self.create_publisher(
            String, p['alerts_topic'], contract_qos.ALERTS)
        self._drivers: Dict[str, _Driver] = {}
        for spec in specs:
            if spec.side not in p['sides']:
                continue
            path = os.path.join(self._tmp, f'{spec.side}.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump({f'{spec.namespace}/v4l2_camera': {
                    'ros__parameters': spec.parameters}}, f)
            watch = DriverWatch(p['startup_s'], p['stale_s'],
                                p['kill_timeout_s'], p['backoff_s'],
                                p['device_retry_s'])
            self._drivers[spec.side] = _Driver(spec, watch, path)
            self.create_subscription(
                CameraInfo, f'{spec.namespace}/camera_info',
                self._info_callback(spec.side), qos_profile_sensor_data)
        self.create_timer(p['check_period_s'], self._check)
        self.create_timer(p['status_log_period_s'], self._log_status)
        self.get_logger().info(
            'side_camera_supervisor started: ' + ', '.join(
                f'{s} {d.device}' for s, d in self._drivers.items())
            + f'; driver {self._exe}')
        self._check()

    def _info_callback(self, side: str):
        def cb(_msg: CameraInfo) -> None:
            self._drivers[side].last_frame = time.monotonic()
        return cb

    # Supervision -----------------------------------------------------------

    def _check(self) -> None:
        if self._closing:
            return
        now = time.monotonic()
        for side, d in self._drivers.items():
            alive = d.alive()
            error = None if alive else device_opens(d.device)
            step = d.watch.step(now, error is None, alive, d.last_frame,
                                error or '')
            for event in step.events:
                self._report(side, d, event)
            if step.action is Action.START:
                self._start(side, d)
            elif step.action is Action.STOP and alive:
                d.proc.send_signal(signal.SIGINT)
            elif step.action is Action.KILL and alive:
                self.get_logger().warn(f'{side}: driver did not stop; '
                                       'killing it')
                d.proc.kill()

    def _start(self, side: str, d: _Driver) -> None:
        cmd = [self._exe, '--ros-args',
               '-r', f'__ns:={d.spec.namespace}',
               '-r', '__node:=v4l2_camera',
               '--params-file', d.params_path]
        try:
            d.proc = subprocess.Popen(cmd, preexec_fn=_die_with_parent)
        except OSError as e:
            d.proc = None
            self._report(side, d, Event(f'driver did not start: {e}', True))
            return
        self.get_logger().info(
            f'{side}: driver started (pid {d.proc.pid}, start '
            f'{d.watch.starts})')

    def _report(self, side: str, d: _Driver, event: Event) -> None:
        text = f'side_cameras: {side} ({d.device}): {event.text}'
        if event.error:
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)
        self._alerts_pub.publish(String(data=text))

    def _log_status(self) -> None:
        self.get_logger().info('side_cameras: ' + ', '.join(
            f'{s} {d.watch.state.value} (starts {d.watch.starts})'
            for s, d in self._drivers.items()))

    def states(self) -> Dict[str, str]:
        """Supervision state per side (for tests)."""
        return {s: d.watch.state.value for s, d in self._drivers.items()}

    def pids(self) -> Dict[str, Optional[int]]:
        """Driver process ids per side (for tests)."""
        return {s: d.proc.pid if d.alive() else None
                for s, d in self._drivers.items()}

    # Shutdown --------------------------------------------------------------

    def destroy_node(self) -> None:
        """Stop every driver (SIGINT, then SIGKILL), then destroy the node."""
        self._closing = True
        drivers = getattr(self, '_drivers', {})
        for d in drivers.values():
            if d.alive():
                d.proc.send_signal(signal.SIGINT)
        deadline = time.monotonic() + self._params['kill_timeout_s']
        for d in drivers.values():
            if d.proc is None:
                continue
            try:
                d.proc.wait(max(0.0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                d.proc.kill()
                d.proc.wait()
        super().destroy_node()


def main(args=None) -> None:
    """Run the side-camera supervisor."""
    run(SideCameraSupervisorNode, args)


if __name__ == '__main__':
    main()
