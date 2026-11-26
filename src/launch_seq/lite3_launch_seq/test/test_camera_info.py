"""
align_node rescales detections by the camera's fx from camera_info.

Run with ROS_LOCALHOST_ONLY=1 and a ROS_DOMAIN_ID no live system uses.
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
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import synth  # noqa: E402

CONFIG = os.path.join(get_package_share_directory('lite3_launch_seq'),
                      'config', 'launch_seq.yaml')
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


class TestCameraInfo(unittest.TestCase):
    """Ball 160 px right of centre in a 640 px image."""

    def test_error_scaled_by_fx(self):
        """A focal length of 920 (twice 460) halves error_px to about 80."""
        rclpy.init()
        n = rclpy.create_node('camera_info_tester')
        statuses = []
        n.create_subscription(LaunchStatus, '/launch_seq/status',
                              lambda m: statuses.append(m),
                              contract_qos.LAUNCH_STATUS)
        pub_state = n.create_publisher(MissionState, '/mission/state',
                                       contract_qos.MISSION_STATE)
        pub_img = n.create_publisher(
            CompressedImage, '/camera/color/image_raw/compressed',
            qos_profile_sensor_data)
        pub_info = n.create_publisher(CameraInfo, '/camera/color/camera_info',
                                      qos_profile_sensor_data)
        pub_imu = n.create_publisher(Imu, '/imu/data',
                                     qos_profile_sensor_data)
        img = CompressedImage()
        img.format = 'jpeg'
        img.data = array.array('B', cv2.imencode(
            '.jpg', synth.scene((480, 240), 30))[1].tobytes())
        info = CameraInfo()
        info.width, info.height = 640, 480
        info.k = [920.0, 0.0, 320.0, 0.0, 920.0, 240.0, 0.0, 0.0, 1.0]
        try:
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=0.02)
            m = MissionState()
            m.state = MissionState.STATE_LAUNCH_ALIGN
            pub_state.publish(m)
            end = time.monotonic() + 4.0
            nxt = time.monotonic()
            while time.monotonic() < end:
                if time.monotonic() >= nxt:
                    img.header.stamp = n.get_clock().now().to_msg()
                    pub_img.publish(img)
                    pub_info.publish(info)
                    pub_imu.publish(LEVEL)
                    nxt += 1.0 / 20.0
                rclpy.spin_once(n, timeout_sec=0.005)
            seen = [s.error_px for s in statuses
                    if s.status == LaunchStatus.STATUS_ALIGNING]
            self.assertTrue(seen, 'never ALIGNING')
            self.assertAlmostEqual(seen[-1], 80.0, delta=5.0)
            m.state = MissionState.STATE_PAUSED
            pub_state.publish(m)
            n.destroy_node()
        finally:
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The node exits cleanly."""

    def test_exit_code(self, proc_info):
        """align_node exits with 0 or a signal."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
