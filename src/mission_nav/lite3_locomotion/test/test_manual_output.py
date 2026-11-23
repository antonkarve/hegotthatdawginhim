"""
locomotion_manager in MANUAL: the output stops so the remote can drive.

The manager runs with robot output and the heartbeat on (redirected to test
topics). While a velocity source streams 0.1 m/s:

1. EXPLORING: velocity and heartbeat codes flow.
2. MANUAL: a few zero velocity messages, then no velocity and no heartbeat
   at all; set_gait answers "manual".
3. EXPLORING again: both flow again.

Also: stairs cells from the registry topic reach the cell rule (GAIT_STAIRS
is no longer refused for want of a stairs cell; without TF it answers
no_pose, not cell_rule or not_supported).
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_interfaces.srv import SetGait
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray
from transfer_interfaces.msg import MotionSimpleCMD

ROBOT_TOPIC = '/test/manual/cmd_vel'
GAIT_TOPIC = '/test/manual/simple_cmd'
HEARTBEAT = 0x21040001
QUIET_S = 2.0


@pytest.mark.rostest
def generate_test_description():
    """Launch locomotion_manager with output and heartbeat on."""
    config = os.path.join(get_package_share_directory('lite3_locomotion'),
                          'config', 'locomotion.yaml')
    manager = launch_ros.actions.Node(
        package='lite3_locomotion', executable='locomotion_manager_node',
        parameters=[config, {'robot_output_enabled': True,
                             'heartbeat_enabled': True,
                             'stairs_gait_enabled': True,
                             'robot_cmd_topic': ROBOT_TOPIC,
                             'gait_cmd_topic': GAIT_TOPIC}],
        output='screen')
    return launch.LaunchDescription([
        manager, launch_testing.actions.ReadyToTest()])


class TestManualOutput(unittest.TestCase):
    """Output in and out of MANUAL."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        n = cls.node = rclpy.create_node('manual_output_probe')
        cls.vel, cls.codes = [], []
        n.create_subscription(Twist, ROBOT_TOPIC,
                              lambda m: cls.vel.append(m.linear.x), 50)
        n.create_subscription(MotionSimpleCMD, GAIT_TOPIC,
                              lambda m: cls.codes.append(m.cmd_code), 50)
        cls.cmd = n.create_publisher(Twist, '/cmd_vel/mux', 10)
        cls.odom = n.create_publisher(Odometry, '/mission_nav/odom',
                                      qos_profile_sensor_data)
        cls.state = n.create_publisher(MissionState, '/mission/state',
                                       contract_qos.MISSION_STATE)
        cls.stairs = n.create_publisher(Int32MultiArray,
                                        '/mission_nav/stairs_cells',
                                        contract_qos.LATCHED)
        cls.gait = n.create_client(SetGait, '/mission_nav/set_gait')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _run(self, seconds, vx=0.1):
        """Stream a command (and still odometry) for a while."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            t = Twist()
            t.linear.x = vx
            self.cmd.publish(t)
            o = Odometry()
            o.header.stamp = self.node.get_clock().now().to_msg()
            self.odom.publish(o)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _set_state(self, state):
        self.state.publish(MissionState(state=state))

    def _call(self, gait):
        self.assertTrue(self.gait.wait_for_service(timeout_sec=10.0))
        fut = self.gait.call_async(SetGait.Request(gait=gait))
        end = time.monotonic() + 5.0
        while not fut.done() and time.monotonic() < end:
            self._run(0.1, vx=0.0)
        return fut.result()

    def test_1_output_stops_in_manual_and_resumes(self):
        """Velocity and heartbeat stop in MANUAL and come back after it."""
        self._set_state(MissionState.STATE_EXPLORING)
        self._run(3.0)
        self.assertIn(0.1, [round(v, 3) for v in self.vel], 'no velocity')
        self.assertIn(HEARTBEAT, self.codes, 'no heartbeat')

        self._set_state(MissionState.STATE_MANUAL)
        self._run(1.0)                      # zeros, then silence
        self.vel.clear()
        self.codes.clear()
        self._run(QUIET_S)
        self.assertEqual(self.vel, [], 'velocity published in MANUAL')
        self.assertEqual(self.codes, [], 'codes published in MANUAL')
        res = self._call(SetGait.Request.GAIT_NORMAL)
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'manual')
        self.assertEqual(self.codes, [])

        self._set_state(MissionState.STATE_EXPLORING)
        self._run(3.0)
        self.assertIn(0.1, [round(v, 3) for v in self.vel],
                      'velocity did not resume')
        self.assertIn(HEARTBEAT, self.codes, 'heartbeat did not resume')

    def test_2_zeros_end_the_stream(self):
        """The last velocity messages before the silence are zero."""
        self._set_state(MissionState.STATE_EXPLORING)
        self._run(1.0)
        self.vel.clear()
        self._set_state(MissionState.STATE_MANUAL)
        self._run(1.5)
        self.assertTrue(self.vel, 'no closing messages')
        tail = self.vel[-3:]
        self.assertEqual([round(v, 6) for v in tail], [0.0] * len(tail))
        self._set_state(MissionState.STATE_EXPLORING)

    def test_3_stairs_cells_come_from_the_registry(self):
        """A stairs cell on the topic lifts cell_rule to the pose check."""
        self._set_state(MissionState.STATE_EXPLORING)
        self.stairs.publish(Int32MultiArray(data=[4, 1]))
        self._run(1.0, vx=0.0)
        res = self._call(SetGait.Request.GAIT_STAIRS)
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'no_pose')      # no arena TF in this test


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """The manager exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
