"""
align_node survives entering and leaving STATE_LAUNCH_ALIGN under images.

Each exit destroys the camera subscription while frames stream in, which
used to kill the node in rclpy's executor (2026-11-26). Run with
ROS_LOCALHOST_ONLY=1 and a ROS_DOMAIN_ID no live system uses.
"""

import array
import os
import sys
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import cv2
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

CONFIG = os.path.join(get_package_share_directory('lite3_launch_seq'),
                      'config', 'launch_seq.yaml')
CAMERA = '/camera/color/image_raw/compressed'

# A valid orientation: launch_seq takes its heading from it.
LEVEL = Imu()
LEVEL.orientation.w = 1.0


@pytest.mark.rostest
def generate_test_description():
    """Launch align_node with the colour detector (a drawn target)."""
    return LaunchDescription([
        Node(package='lite3_launch_seq', executable='align_node',
             name='align_node', output='screen',
             parameters=[CONFIG, {'detector_backend': 'colour'}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestResubscribe(unittest.TestCase):
    """Many entries and exits while images arrive at 60 Hz."""

    def test_enter_leave_many_times(self, proc_info):
        """Node alive, camera unsubscribed when IDLE, ALIGNING again."""
        rclpy.init()
        n = rclpy.create_node('resubscribe_tester')
        statuses = []
        n.create_subscription(LaunchStatus, '/launch_seq/status',
                              lambda m: statuses.append(m),
                              contract_qos.LAUNCH_STATUS)
        pub_state = n.create_publisher(MissionState, '/mission/state',
                                       contract_qos.MISSION_STATE)
        pub_img = n.create_publisher(CompressedImage, CAMERA,
                                     qos_profile_sensor_data)
        pub_imu = n.create_publisher(Imu, '/imu/data',
                                     qos_profile_sensor_data)
        img = CompressedImage()
        img.format = 'jpeg'
        img.data = array.array('B', cv2.imencode(
            '.jpg', synth.scene((480, 240), 30))[1].tobytes())

        def feed(seconds, state=None):
            end = time.monotonic() + seconds
            nxt = time.monotonic()
            while time.monotonic() < end:
                if time.monotonic() >= nxt:
                    if state is not None:
                        m = MissionState()
                        m.state = state
                        pub_state.publish(m)
                        state = None
                    img.header.stamp = n.get_clock().now().to_msg()
                    pub_img.publish(img)
                    pub_imu.publish(LEVEL)
                    nxt += 1.0 / 60.0
                rclpy.spin_once(n, timeout_sec=0.002)

        try:
            feed(2.0)
            for i in range(25):
                feed(0.15 + 0.02 * (i % 5),
                     MissionState.STATE_LAUNCH_ALIGN)
                feed(0.1 + 0.03 * (i % 4), MissionState.STATE_PAUSED)
            feed(1.0)
            self.assertEqual(n.count_subscribers(CAMERA), 0,
                             'camera still subscribed while IDLE')
            statuses.clear()
            feed(3.0, MissionState.STATE_LAUNCH_ALIGN)
            self.assertTrue(
                any(m.status == LaunchStatus.STATUS_ALIGNING
                    for m in statuses), 'not ALIGNING after the cycles')
            feed(1.0, MissionState.STATE_PAUSED)
            n.destroy_node()
        finally:
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The node never died during the cycles."""

    def test_exit_code(self, proc_info):
        """align_node exits with 0 or a signal."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
