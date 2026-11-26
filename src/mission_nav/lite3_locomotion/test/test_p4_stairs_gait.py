"""
P4 G5 (node level): GAIT_STAIRS under the cell rule; exit AI first.

locomotion_manager runs with robot output redirected to test-only topics,
stairs_gait_enabled and stairs cell (0, 2). The probe moves the robot
between cells with TF arena -> base_footprint and keeps it still on
/mission_nav/odom, then calls set_gait and reads the codes sent.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_mission_nav_interfaces.srv import SetGait
from nav_msgs.msg import Odometry
import pytest
import rclpy
from tf2_ros import TransformBroadcaster
from transfer_interfaces.msg import MotionSimpleCMD

GAIT_TOPIC = '/p4test/simple_cmd'
AI_ENTER, AI_BASIC, AI_EXIT = 0x21010528, 0x2101052A, 0x2101052B
NORMAL_CODE = 0x21010401      # locomotion.yaml normal_gait_code (RUG general, 2026-11-27)
HEARTBEAT = 0x21040001
PITCH = 1.02
STEP_S = 1.0                    # ai_step_delay_s (locomotion.yaml)


@pytest.mark.rostest
def generate_test_description():
    """Launch locomotion_manager with the stairs gait enabled."""
    config = os.path.join(get_package_share_directory('lite3_locomotion'),
                          'config', 'locomotion.yaml')
    manager = launch_ros.actions.Node(
        package='lite3_locomotion', executable='locomotion_manager_node',
        parameters=[config, {'robot_output_enabled': True,
                             'robot_cmd_topic': '/p4test/cmd_vel',
                             'gait_cmd_topic': GAIT_TOPIC,
                             'stairs_gait_enabled': True,
                             'stairs_cells_set': True,
                             'stairs_cells': [0, 2]}],
        output='screen')
    return launch.LaunchDescription([manager,
                                     launch_testing.actions.ReadyToTest()])


class TestStairsGait(unittest.TestCase):
    """Cell rule, code order, no repeat, exit AI first."""

    @classmethod
    def setUpClass(cls):
        """Create the probe."""
        rclpy.init()
        cls.node = rclpy.create_node('p4_gait_probe')
        cls.tf = TransformBroadcaster(cls.node)
        cls.odom = cls.node.create_publisher(Odometry, '/mission_nav/odom',
                                             10)
        cls.codes = []
        cls.node.create_subscription(
            MotionSimpleCMD, GAIT_TOPIC,
            lambda m: cls.codes.append(m.cmd_code)
            if m.cmd_code != HEARTBEAT else None, 10)
        cls.gait = cls.node.create_client(SetGait, '/mission_nav/set_gait')
        cls.cell = (1, 1)

    @classmethod
    def tearDownClass(cls):
        """Shut the probe down."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = self.node.get_clock().now().to_msg()
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = 'arena'
            t.child_frame_id = 'base_footprint'
            t.transform.translation.x = self.cell[0] * PITCH
            t.transform.translation.y = self.cell[1] * PITCH
            t.transform.rotation.w = 1.0
            self.tf.sendTransform(t)
            o = Odometry()
            o.header.stamp = now
            o.pose.pose.orientation.w = 1.0
            self.odom.publish(o)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _set_gait(self, gait):
        # Keep odometry flowing while waiting: a blocking wait can outlast
        # stopped_max_age_s under load, and the node then refuses (fails safe).
        end = time.monotonic() + 10.0
        while not self.gait.service_is_ready() and time.monotonic() < end:
            self._spin(0.05)
        self.assertTrue(self.gait.service_is_ready())
        fut = self.gait.call_async(SetGait.Request(gait=gait))
        end = time.monotonic() + 5.0
        while not fut.done() and time.monotonic() < end:
            self._spin(0.05)
        self.assertTrue(fut.done(), 'set_gait timed out')
        return fut.result()

    def test_stairs_gait_sequence(self):
        """Refused away from the stairs; enter/basic; no repeat; exit first."""
        self._spin(2.0)                         # TF and stillness
        res = self._set_gait(SetGait.Request.GAIT_STAIRS)
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'cell_rule')
        self._spin(0.5)
        self.assertEqual(self.codes, [])

        self.cell = (0, 1)                      # the cell before the stairs
        self._spin(1.0)
        res = self._set_gait(SetGait.Request.GAIT_STAIRS)
        self.assertTrue(res.success, res.error)
        self._spin(STEP_S + 1.0)
        self.assertEqual(self.codes, [AI_ENTER, AI_BASIC])

        res = self._set_gait(SetGait.Request.GAIT_STAIRS)
        self.assertTrue(res.success, res.error)
        self._spin(STEP_S + 0.5)
        self.assertEqual(self.codes, [AI_ENTER, AI_BASIC])   # nothing new

        self.cell = (1, 1)                      # leaving: allowed anywhere
        self._spin(1.0)
        res = self._set_gait(SetGait.Request.GAIT_NORMAL)
        self.assertTrue(res.success, res.error)
        self._spin(STEP_S + 1.0)
        self.assertEqual(self.codes, [AI_ENTER, AI_BASIC, AI_EXIT,
                                      NORMAL_CODE])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """locomotion_manager exits cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
