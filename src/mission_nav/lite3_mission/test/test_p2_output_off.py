"""
P2 gate G7: with default launch arguments nothing can reach the robot.

Starts mission_nav.launch.py with defaults (robot_output false), plays a nav
velocity source with the pause lock released and asks for a gait. Pass: no
publisher on the robot's /cmd_vel or /simple_cmd, no message on either for
OBSERVE_S, and set_gait answers output_disabled.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from lite3_mission_nav_interfaces.srv import SetGait
import pytest
import rclpy
from sim_helpers import clean_stale_shm
from std_msgs.msg import Bool
from transfer_interfaces.msg import MotionSimpleCMD

ROBOT_TOPICS = ['/cmd_vel', '/simple_cmd']
OBSERVE_S = 10.0
PUBLISH_PERIOD_S = 0.05
SERVICE_TIMEOUT_S = 10.0


@pytest.mark.rostest
def generate_test_description():
    """Launch mission_nav.launch.py with default arguments."""
    clean_stale_shm()
    launch_file = os.path.join(
        get_package_share_directory('lite3_mission'),
        'launch', 'mission_nav.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file)),
        launch_testing.actions.ReadyToTest(),
    ])


class TestOutputOff(unittest.TestCase):
    """No robot output with defaults."""

    def test_no_robot_output(self):
        """No publisher, no message, gait refused as output_disabled."""
        rclpy.init()
        node = rclpy.create_node('p2_output_off_probe')
        try:
            self._run(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    def _run(self, node):
        received = []
        node.create_subscription(Twist, '/cmd_vel', received.append, 10)
        node.create_subscription(MotionSimpleCMD, '/simple_cmd',
                                 received.append, 10)
        nav = node.create_publisher(Twist, '/cmd_vel/nav', 10)
        lock = node.create_publisher(Bool, '/mission_nav/pause', 10)
        gait = node.create_client(SetGait, '/mission_nav/set_gait')
        self.assertTrue(gait.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S),
                        'set_gait service not available')
        future = gait.call_async(SetGait.Request(gait=SetGait.Request.GAIT_NORMAL))

        cmd = Twist()
        cmd.linear.x = 0.2
        end = time.monotonic() + OBSERVE_S
        next_pub = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= next_pub:
                nav.publish(cmd)
                lock.publish(Bool(data=False))
                next_pub = time.monotonic() + PUBLISH_PERIOD_S
            rclpy.spin_once(node, timeout_sec=0.01)

        self.assertTrue(future.done(), 'set_gait did not answer')
        self.assertFalse(future.result().success)
        self.assertEqual(future.result().error, 'output_disabled')
        for topic in ROBOT_TOPICS:
            publishers = [i.node_name
                          for i in node.get_publishers_info_by_topic(topic)]
            self.assertEqual(publishers, [], f'publisher on {topic}')
        self.assertEqual(received, [], 'message reached a robot topic')
