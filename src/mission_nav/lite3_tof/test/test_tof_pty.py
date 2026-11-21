"""
P4 G2: tof_node against a fake serial port (pty).

The test writes frames to a pseudo-terminal at 15 Hz through a symlink that
tof_node opens as its port. Halfway, the pty is closed (a lost ESP32) and a
new one is linked in its place; tof_node must reopen it and publish again.
"""

import math
import os
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_tof.core.serial_protocol import encode
import numpy as np
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

RATE_HZ = 15.0
PHASE_S = 4.0
MIN_RATE_FRACTION = 0.8          # published at >= 80 % of the frame rate
LINK = os.path.join(tempfile.gettempdir(), f'lite3_tof_pty_{os.getpid()}')


@pytest.mark.rostest
def generate_test_description():
    """Launch tof_node on the pty symlink, serial enabled."""
    config = os.path.join(get_package_share_directory('lite3_tof'),
                          'config', 'tof.yaml')
    node = launch_ros.actions.Node(
        package='lite3_tof', executable='tof_node',
        parameters=[config, {'serial_enabled': True, 'port': LINK,
                             'baud': 115200, 'reconnect_period_s': 0.5}],
        output='screen')
    return launch.LaunchDescription([node,
                                     launch_testing.actions.ReadyToTest()])


class FakePort:
    """A pty behind a fixed symlink; frames written by a thread."""

    def __init__(self) -> None:
        self.master = None
        self.slave = None
        self.stop = threading.Event()
        self.writing = threading.Event()
        self.seq = 0
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def connect(self) -> None:
        """Create a new pty and point the symlink at it."""
        self.master, self.slave = os.openpty()
        tmp = LINK + '.new'
        if os.path.lexists(tmp):
            os.remove(tmp)
        os.symlink(os.ttyname(self.slave), tmp)
        os.replace(tmp, LINK)
        self.writing.set()

    def disconnect(self) -> None:
        """Close the pty, as when the ESP32 is unplugged."""
        self.writing.clear()
        time.sleep(0.1)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass

    def _run(self) -> None:
        dist = [400 + 10 * i for i in range(64)]
        status = [5] * 63 + [255]
        while not self.stop.is_set():
            if self.writing.is_set():
                try:
                    os.write(self.master, encode(self.seq, dist, status))
                    self.seq += 1
                except OSError:
                    pass
            time.sleep(1.0 / RATE_HZ)

    def close(self) -> None:
        """Stop writing and remove the pty and link."""
        self.stop.set()
        self.disconnect()
        if os.path.lexists(LINK):
            os.remove(LINK)


class TestTofPty(unittest.TestCase):
    """Rate, content and reconnect."""

    @classmethod
    def setUpClass(cls):
        """Start the fake port and a probe node."""
        cls.port = FakePort()
        cls.port.connect()
        rclpy.init()
        cls.node = rclpy.create_node('tof_pty_probe')
        cls.msgs = []
        cls.node.create_subscription(
            Image, '/mission_nav/tof',
            lambda m: cls.msgs.append((time.monotonic(), m)),
            qos_profile_sensor_data)

    @classmethod
    def tearDownClass(cls):
        """Shut down."""
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.port.close()

    def _spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _rate(self, since):
        return sum(1 for t, _ in self.msgs if t >= since)

    def test_rate_content_reconnect(self):
        """Publishes 8 x 8 32FC1 at the frame rate; recovers after loss."""
        self._spin(2.0)                         # node opens the port
        t0 = time.monotonic()
        self._spin(PHASE_S)
        n1 = self._rate(t0)
        self.assertGreaterEqual(n1, MIN_RATE_FRACTION * RATE_HZ * PHASE_S,
                                f'{n1} images in {PHASE_S} s')
        m = self.msgs[-1][1]
        self.assertEqual((m.height, m.width, m.encoding), (8, 8, '32FC1'))
        self.assertEqual(m.header.frame_id, 'tof_link')
        v = np.frombuffer(bytes(m.data), dtype='<f4')
        self.assertAlmostEqual(float(v[0]), 0.40, places=3)
        self.assertAlmostEqual(float(v[62]), 1.02, places=3)
        self.assertTrue(math.isnan(float(v[63])))   # invalid status

        self.port.disconnect()
        self._spin(1.5)
        self.port.connect()
        self._spin(2.0)                         # reconnect period 0.5 s
        t1 = time.monotonic()
        self._spin(PHASE_S)
        n2 = self._rate(t1)
        self.assertGreaterEqual(n2, MIN_RATE_FRACTION * RATE_HZ * PHASE_S,
                                f'after reconnect: {n2} images in {PHASE_S} s')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """tof_node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
