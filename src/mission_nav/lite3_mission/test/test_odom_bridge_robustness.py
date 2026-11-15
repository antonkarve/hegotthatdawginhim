"""
odom_bridge robustness: robot clock jump, IMU dropout, out-of-order odometry.

Fake /leg_odom2 and /imu/data are stamped with a robot clock far behind the
local clock (SPEC_MISSION_NAV.md section 2.11). One node runs through the
scenarios in order.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_mission.core.frames import quat_from_rpy, rpy_from_quat
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time as RclTime
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener

ROBOT_CLOCK_BEHIND_S = 1794393761.66
REBOOT_SHIFT_S = 2900.0        # robot clock restarts near 100 s
RATE_HZ = 26.0
ROLL, PITCH, YAW = 0.1, -0.2, 0.5
POSITION = (1.0, 2.0, 0.32)
STALE_X = 99.0
STALE_AGE_S = 0.5              # below offset_reset_s, so not taken as a jump
MAX_STAMP_ERROR_S = 0.2


@pytest.mark.rostest
def generate_test_description():
    """Launch only the odom_bridge node with its package config."""
    config = os.path.join(get_package_share_directory('lite3_mission'),
                          'config', 'mission_nav.yaml')
    node = launch_ros.actions.Node(
        package='lite3_mission', executable='odom_bridge_node',
        parameters=[config], output='screen')
    return launch.LaunchDescription([
        node, launch_testing.actions.ReadyToTest()])


def _time(seconds: float) -> Time:
    return Time(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))


class TestOdomBridgeRobustness(unittest.TestCase):
    """Run the scenarios against one bridge instance."""

    @classmethod
    def setUpClass(cls):
        """Create the probe node, publishers and TF listener."""
        rclpy.init()
        cls.node = rclpy.create_node('p1_odom_bridge_robust_probe')
        cls.odom_pub = cls.node.create_publisher(Odometry, '/leg_odom2', 10)
        cls.imu_pub = cls.node.create_publisher(Imu, '/imu/data', 10)
        cls.received = []
        cls.node.create_subscription(
            Odometry, '/mission_nav/odom', cls.received.append, 10)
        cls.buffer = Buffer()
        cls.listener = TransformListener(cls.buffer, cls.node)

    @classmethod
    def tearDownClass(cls):
        """Shut the probe down."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def _now_s(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _odom(self, stamp_s: float, x: float) -> Odometry:
        odom = Odometry()
        odom.header.stamp = _time(stamp_s)
        p = odom.pose.pose.position
        p.x, p.y, p.z = x, POSITION[1], POSITION[2]
        o = odom.pose.pose.orientation
        o.x, o.y, o.z, o.w = quat_from_rpy(0.0, 0.0, YAW)
        return odom

    def _feed(self, duration_s: float, shift_s: float = 0.0,
              imu: bool = True) -> None:
        q_full = quat_from_rpy(ROLL, PITCH, YAW)
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            stamp_s = self._now_s() - ROBOT_CLOCK_BEHIND_S - shift_s
            if imu:
                msg = Imu()
                msg.header.stamp = _time(stamp_s)
                msg.header.frame_id = 'base_link'
                o = msg.orientation
                o.x, o.y, o.z, o.w = q_full
                self.imu_pub.publish(msg)
            self.odom_pub.publish(self._odom(stamp_s, POSITION[0]))
            rclpy.spin_once(self.node, timeout_sec=1.0 / RATE_HZ)

    def _spin(self, duration_s: float) -> None:
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _check_fresh_tf(self, tilt: bool, label: str) -> None:
        now = self.node.get_clock().now()
        tf = self.buffer.lookup_transform(
            'odom', 'base_link', RclTime(), Duration(seconds=1.0))
        age = (now - RclTime.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        self.assertLess(abs(age), MAX_STAMP_ERROR_S, f'{label}: TF age {age:.3f} s')
        r = tf.transform.rotation
        roll, pitch, yaw = rpy_from_quat((r.x, r.y, r.z, r.w))
        exp_roll, exp_pitch = (ROLL, PITCH) if tilt else (0.0, 0.0)
        self.assertAlmostEqual(roll, exp_roll, places=3, msg=label)
        self.assertAlmostEqual(pitch, exp_pitch, places=3, msg=label)
        self.assertAlmostEqual(yaw, YAW, places=3, msg=label)

    def test_scenarios(self):
        """Clock jump, IMU dropout and stale odometry are all handled."""
        self._feed(2.0)
        self._check_fresh_tf(tilt=True, label='baseline')

        # Robot reboot: its clock jumps back; the bridge must re-sync.
        self._feed(3.0, shift_s=REBOOT_SHIFT_S)
        self._check_fresh_tf(tilt=True, label='after clock jump')

        # IMU stops: position keeps flowing, tilt falls back to level.
        self._feed(1.5, shift_s=REBOOT_SHIFT_S, imu=False)
        self._check_fresh_tf(tilt=False, label='during IMU dropout')

        # IMU resumes: tilt comes back.
        self._feed(1.5, shift_s=REBOOT_SHIFT_S)
        self._check_fresh_tf(tilt=True, label='after IMU recovery')

        # A stale, out-of-order odometry message must not be published.
        stale_s = (self._now_s() - ROBOT_CLOCK_BEHIND_S - REBOOT_SHIFT_S
                   - STALE_AGE_S)
        self.received.clear()
        self.odom_pub.publish(self._odom(stale_s, STALE_X))
        self._spin(0.5)
        self._feed(0.5, shift_s=REBOOT_SHIFT_S)
        self.assertTrue(self.received, 'no odometry after stale message')
        xs = [m.pose.pose.position.x for m in self.received]
        self.assertNotIn(STALE_X, xs, 'stale odometry was published')
        stamps = [RclTime.from_msg(m.header.stamp).nanoseconds
                  for m in self.received]
        self.assertEqual(stamps, sorted(stamps), 'odometry stamps not increasing')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has shut down."""

    def test_exit_codes(self, proc_info):
        """The node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
