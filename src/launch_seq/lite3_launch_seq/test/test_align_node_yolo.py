"""
P1Y-A5: align_node with the yolo backend loads its model only in LAUNCH_ALIGN.

A fixed-output model reports a ball right of centre whatever the image.
Run with ROS_LOCALHOST_ONLY=1 and a ROS_DOMAIN_ID no live system uses.
"""

import array
import os
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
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
from sensor_msgs.msg import Image, Imu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fixed_model  # noqa: E402
import synth  # noqa: E402

CONFIG = os.path.join(get_package_share_directory('lite3_launch_seq'),
                      'config', 'launch_seq.yaml')


@pytest.mark.rostest
def generate_test_description():
    """Launch align_node with the yolo backend and a fixed-output model."""
    model = fixed_model.make_model(
        os.path.join(tempfile.mkdtemp(), 'ball_openvino'),
        [(480.0, 240.0, 60.0, 60.0, 0.9)])
    node = Node(package='lite3_launch_seq', executable='align_node',
                name='align_node', output='screen',
                parameters=[CONFIG, {'detector_backend': 'yolo',
                                     'image_transport': 'raw',
                                     'yolo.model': model,
                                     'yolo.refine': False}])
    return LaunchDescription([node, launch_testing.actions.ReadyToTest()]), \
        {'align': node}


class TestYoloBackend(unittest.TestCase):
    """Model loaded on entry, used, and released on leaving."""

    @classmethod
    def setUpClass(cls):
        """Create the test node and its publishers and subscribers."""
        rclpy.init()
        cls.node = rclpy.create_node('align_node_yolo_tester')
        cls.statuses, cls.cmds = [], []
        n = cls.node
        n.create_subscription(LaunchStatus, '/launch_seq/status',
                              lambda m: cls.statuses.append(m),
                              contract_qos.LAUNCH_STATUS)
        n.create_subscription(Twist, '/launch_seq/cmd_vel',
                              lambda m: cls.cmds.append(m),
                              contract_qos.LAUNCH_CMD_VEL)
        cls.pub_state = n.create_publisher(
            MissionState, '/mission/state', contract_qos.MISSION_STATE)
        cls.pub_img = n.create_publisher(
            Image, '/camera/color/image_raw', qos_profile_sensor_data)
        cls.pub_imu = n.create_publisher(Imu, '/imu/data',
                                         qos_profile_sensor_data)
        bgr = synth.background(0)
        img = Image()
        img.height, img.width = bgr.shape[:2]
        img.encoding = 'bgr8'
        img.step = img.width * 3
        # array.array, not bytes: publishing bytes costs about 130 ms per
        # frame in rclpy and delays this probe's own callbacks.
        img.data = array.array('B', bgr.tobytes())
        cls.img = img

    @classmethod
    def tearDownClass(cls):
        """Destroy the test node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def _state(self, s):
        m = MissionState()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.state = s
        self.pub_state.publish(m)

    def _feed(self, seconds):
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
                self.pub_imu.publish(m)
                next_imu += 1.0 / 50.0
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def test_load_use_release(self, proc_output, align):
        """No model before LAUNCH_ALIGN; loaded and turning in it; released."""
        self._feed(3.0)
        self.assertNotIn('detector model loaded',
                         ''.join(o.text.decode() for o in
                                 proc_output[align]))
        self.assertEqual(self.cmds, [], 'commands while IDLE')

        self._state(MissionState.STATE_LAUNCH_ALIGN)
        proc_output.assertWaitFor('detector model loaded', process=align,
                                  timeout=10)
        self._feed(3.0)
        aligning = [m for m in self.statuses
                    if m.status == LaunchStatus.STATUS_ALIGNING]
        self.assertTrue(aligning, 'never ALIGNING')
        self.assertGreater(aligning[-1].error_px, 100.0)
        self.assertTrue(any(c.angular.z < 0.0 for c in self.cmds),
                        'did not turn clockwise towards a ball on the right')

        self._state(MissionState.STATE_PAUSED)
        proc_output.assertWaitFor('detector model released', process=align,
                                  timeout=5)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The node exits cleanly."""

    def test_exit_code(self, proc_info):
        """align_node exits with 0 or SIGINT."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
