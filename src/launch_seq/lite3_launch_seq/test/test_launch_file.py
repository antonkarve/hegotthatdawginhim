"""
The launch file starts align_node with the config's image_transport.

Run with ROS_LOCALHOST_ONLY=1 and a ROS_DOMAIN_ID no live system uses.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
import yaml

SHARE = get_package_share_directory('lite3_launch_seq')


@pytest.mark.rostest
def generate_test_description():
    """Include the shipped launch file with no arguments."""
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(SHARE, 'launch', 'launch_seq.launch.py'))),
        launch_testing.actions.ReadyToTest(),
    ])


class TestLaunchFile(unittest.TestCase):
    """The parameter the node runs with equals the config's."""

    def test_image_transport_from_config(self):
        """No launch default overrides the config (robot, 2026-11-26)."""
        with open(os.path.join(SHARE, 'config', 'launch_seq.yaml'),
                  encoding='utf-8') as f:
            want = yaml.safe_load(f)['align_node']['ros__parameters'][
                'image_transport']
        rclpy.init()
        try:
            node = rclpy.create_node('launch_file_tester')
            cli = node.create_client(GetParameters,
                                     '/align_node/get_parameters')
            self.assertTrue(cli.wait_for_service(timeout_sec=20.0),
                            'align_node did not start')
            req = GetParameters.Request(names=['image_transport'])
            fut = cli.call_async(req)
            end = time.monotonic() + 10.0
            while not fut.done() and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertTrue(fut.done(), 'no answer from align_node')
            self.assertEqual(fut.result().values[0].string_value, want)
            node.destroy_node()
        finally:
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The node exits cleanly."""

    def test_exit_code(self, proc_info):
        """align_node exits with 0 or a signal."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
