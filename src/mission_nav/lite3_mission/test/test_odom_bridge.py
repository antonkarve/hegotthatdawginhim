"""
P1 gate G7: odom_bridge restamps robot-clock inputs and publishes TF.

Fake /leg_odom2 and /imu/data are stamped with a robot clock far behind the
local clock, as on the real robot (SPEC_MISSION_NAV.md section 2.11).
"""

import math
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
RATE_HZ = 26.0
RUN_S = 4.0
ROLL, PITCH, YAW = 0.1, -0.2, 0.5
POSITION = (1.0, 2.0, 0.32)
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


def _robot_stamp(now_s: float) -> Time:
    s = now_s - ROBOT_CLOCK_BEHIND_S
    return Time(sec=int(s), nanosec=int((s % 1) * 1e9))


class TestOdomBridge(unittest.TestCase):
    """Feed fake robot data and check the outputs."""

    @classmethod
    def setUpClass(cls):
        """Create the probe node, publishers and TF listener."""
        rclpy.init()
        cls.node = rclpy.create_node('p1_odom_bridge_probe')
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

    def _feed(self, duration_s):
        q_full = quat_from_rpy(ROLL, PITCH, YAW)
        q_yaw = quat_from_rpy(0.0, 0.0, YAW)
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            now_s = self.node.get_clock().now().nanoseconds * 1e-9
            stamp = _robot_stamp(now_s)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.pose.pose.position.x, odom.pose.pose.position.y, \
                odom.pose.pose.position.z = POSITION
            (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
             odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q_yaw
            odom.twist.twist.linear.x = 0.3
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = 'base_link'
            (imu.orientation.x, imu.orientation.y, imu.orientation.z,
             imu.orientation.w) = q_full
            self.imu_pub.publish(imu)
            self.odom_pub.publish(odom)
            rclpy.spin_once(self.node, timeout_sec=1.0 / RATE_HZ)

    def test_outputs(self):
        """TF and odometry carry corrected stamps, frames and tilt."""
        self._feed(RUN_S)
        now = self.node.get_clock().now()

        tf_full = self.buffer.lookup_transform(
            'odom', 'base_link', RclTime(), Duration(seconds=1.0))
        age = (now - RclTime.from_msg(tf_full.header.stamp)).nanoseconds * 1e-9
        self.assertLess(abs(age), MAX_STAMP_ERROR_S, f'TF age {age:.3f} s')
        t = tf_full.transform.translation
        self.assertAlmostEqual(t.x, POSITION[0], places=3)
        self.assertAlmostEqual(t.y, POSITION[1], places=3)
        self.assertAlmostEqual(t.z, POSITION[2], places=3)
        r = tf_full.transform.rotation
        roll, pitch, yaw = rpy_from_quat((r.x, r.y, r.z, r.w))
        self.assertAlmostEqual(roll, ROLL, places=3)
        self.assertAlmostEqual(pitch, PITCH, places=3)
        self.assertAlmostEqual(yaw, YAW, places=3)

        tf_fp = self.buffer.lookup_transform(
            'odom', 'base_footprint', RclTime(), Duration(seconds=1.0))
        self.assertAlmostEqual(tf_fp.transform.translation.z, 0.0, places=6)
        r = tf_fp.transform.rotation
        fp_roll, fp_pitch, _ = rpy_from_quat((r.x, r.y, r.z, r.w))
        self.assertAlmostEqual(fp_roll, 0.0, places=6)
        self.assertAlmostEqual(fp_pitch, 0.0, places=6)

        self.assertTrue(self.received, 'no /mission_nav/odom received')
        last = self.received[-1]
        self.assertEqual(last.header.frame_id, 'odom')
        self.assertEqual(last.child_frame_id, 'base_footprint')
        odom_age = (now - RclTime.from_msg(last.header.stamp)).nanoseconds
        self.assertLess(abs(odom_age * 1e-9), MAX_STAMP_ERROR_S)
        self.assertAlmostEqual(last.twist.twist.linear.x, 0.3, places=6)
        self.assertFalse(math.isnan(last.pose.pose.position.x))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has shut down."""

    def test_exit_codes(self, proc_info):
        """The node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
