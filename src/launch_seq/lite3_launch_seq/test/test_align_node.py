"""
P0-A6: align_node with fake mission state, synthetic images and a fake IMU.

Also checks that the camera is subscribed only in STATE_LAUNCH_ALIGN.

Run with ROS_LOCALHOST_ONLY=1 and a ROS_DOMAIN_ID no live system uses.
"""

import array
import math
import os
import sys
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import LaunchStatus, MissionState
from lite3_launch_seq import contract_qos
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import synth  # noqa: E402

CAMERA = '/camera/color/image_raw/compressed'
CONFIG = os.path.join(get_package_share_directory('lite3_launch_seq'),
                      'config', 'launch_seq.yaml')


@pytest.mark.rostest
def generate_test_description():
    """Launch align_node with the shipped config, colour detector."""
    return LaunchDescription([
        Node(package='lite3_launch_seq', executable='align_node',
             name='align_node', output='screen',
             # The drawn disc is the colour detector's target; the ball
             # model is tested in the node by test_align_node_yolo.py.
             parameters=[CONFIG, {'detector_backend': 'colour'}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestAlignNode(unittest.TestCase):
    """Drive the node through IDLE, ALIGNING and back to IDLE."""

    @classmethod
    def setUpClass(cls):
        """Create the test node and its publishers and subscribers."""
        rclpy.init()
        cls.node = rclpy.create_node('align_node_tester')
        cls.statuses = []
        cls.cmds = []
        late = rclpy.create_node('late_status_listener')
        cls.late = late
        cls.late_statuses = []
        n = cls.node
        n.create_subscription(
            LaunchStatus, '/launch_seq/status',
            lambda m: cls.statuses.append((time.monotonic(), m)),
            contract_qos.LAUNCH_STATUS)
        n.create_subscription(
            Twist, '/launch_seq/cmd_vel',
            lambda m: cls.cmds.append((time.monotonic(), m)),
            contract_qos.LAUNCH_CMD_VEL)
        cls.pub_state = n.create_publisher(
            MissionState, '/mission/state', contract_qos.MISSION_STATE)
        cls.pub_img = n.create_publisher(
            CompressedImage, CAMERA, qos_profile_sensor_data)
        cls.pub_imu = n.create_publisher(Imu, '/imu/data',
                                         qos_profile_sensor_data)
        # Ball right of centre: the node should turn clockwise.
        bgr = synth.scene((480, 240), 30)
        # The shipped config reads the compressed stream.
        img = CompressedImage()
        img.format = 'jpeg'
        # array.array, not bytes: publishing bytes costs about 130 ms per
        # frame in rclpy and delays this probe's own callbacks.
        img.data = array.array('B', cv2.imencode('.jpg', bgr)[1].tobytes())
        cls.img = img

    @classmethod
    def tearDownClass(cls):
        """Destroy the test nodes."""
        cls.node.destroy_node()
        cls.late.destroy_node()
        rclpy.shutdown()

    def _state(self, s):
        m = MissionState()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.state = s
        self.pub_state.publish(m)

    def _feed(self, seconds, imu_wz=0.0):
        """Spin while sending images at 15 Hz and IMU at 50 Hz."""
        end = time.monotonic() + seconds
        next_img = next_imu = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_img:
                self.img.header.stamp = self.node.get_clock().now().to_msg()
                self.pub_img.publish(self.img)
                next_img += 1.0 / 15.0
            if now >= next_imu:
                m = Imu()
                m.orientation.w = 1.0      # level, facing yaw 0
                m.header.stamp = self.node.get_clock().now().to_msg()
                m.angular_velocity.z = imu_wz
                self.pub_imu.publish(m)
                next_imu += 1.0 / 50.0
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def test_sequence(self):
        """IDLE latched, rates in LAUNCH_ALIGN, silence after leaving."""
        # 1. Startup: IDLE, transient local, no commands.
        self._feed(3.0)
        self.assertTrue(self.statuses, 'no status at startup')
        self.assertEqual(self.statuses[-1][1].status, LaunchStatus.STATUS_IDLE)
        self.assertEqual(self.cmds, [], 'commands while IDLE')
        self.assertEqual(self.node.count_subscribers(CAMERA), 0,
                         'camera subscribed while IDLE')

        # A late subscriber still gets the latest status (transient local).
        self.late.create_subscription(
            LaunchStatus, '/launch_seq/status',
            lambda m: self.late_statuses.append(m),
            contract_qos.LAUNCH_STATUS)
        end = time.monotonic() + 2.0
        while time.monotonic() < end and not self.late_statuses:
            rclpy.spin_once(self.late, timeout_sec=0.05)
        self.assertTrue(self.late_statuses, 'status not transient local')

        # 2. Enter LAUNCH_ALIGN for 3 s.
        self._state(MissionState.STATE_LAUNCH_ALIGN)
        t_in = time.monotonic()
        self._feed(3.0)
        t_out = time.monotonic()
        self.assertEqual(self.node.count_subscribers(CAMERA), 1,
                         'camera not subscribed in LAUNCH_ALIGN')
        in_cmds = [(t, m) for t, m in self.cmds if t_in + 0.5 <= t <= t_out]
        in_stat = [(t, m) for t, m in self.statuses if t_in + 0.5 <= t <= t_out]
        span = t_out - (t_in + 0.5)
        self.assertGreaterEqual(len(in_cmds) / span, 10.0, 'cmd rate < 10 Hz')
        self.assertGreaterEqual(len(in_stat) / span, 1.0,
                                'status rate < 1 Hz')
        aligning = [m for _, m in in_stat
                    if m.status == LaunchStatus.STATUS_ALIGNING]
        self.assertTrue(aligning, 'never ALIGNING')
        self.assertGreater(aligning[-1].error_px, 100.0)
        self.assertGreater(aligning[-1].confidence, 0.5)
        for _, m in in_cmds:
            self.assertEqual((m.linear.x, m.linear.y, m.linear.z,
                              m.angular.x, m.angular.y), (0.0,) * 5)
            self.assertLessEqual(abs(m.angular.z), 0.3)
        self.assertTrue(any(m.angular.z < 0.0 for _, m in in_cmds),
                        'did not turn clockwise towards a target on the right')

        # 3. Leave: IDLE and no commands within 0.5 s.
        self._state(MissionState.STATE_PAUSED)
        t_leave = time.monotonic()
        self._feed(2.0)
        late_cmds = [t for t, _ in self.cmds if t > t_leave + 0.5]
        self.assertEqual(late_cmds, [], 'commands after leaving the state')
        idle = [t for t, m in self.statuses
                if t > t_leave and m.status == LaunchStatus.STATUS_IDLE]
        self.assertTrue(idle and idle[0] - t_leave <= 0.5,
                        'no IDLE within 0.5 s of leaving')
        self.assertTrue(math.isnan(self.statuses[-1][1].error_px))
        self.assertEqual(self.node.count_subscribers(CAMERA), 0,
                         'camera still subscribed after leaving')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The node exits cleanly."""

    def test_exit_code(self, proc_info):
        """align_node exits with 0 or SIGINT."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
