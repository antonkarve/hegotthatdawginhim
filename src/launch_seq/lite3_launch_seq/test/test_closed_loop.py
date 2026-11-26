"""
P2-A1..A3: closed loop through mission_nav's gate and mux, simulated robot.

Chain under test, as on the robot:
  align_node -> /launch_seq/cmd_vel -> locomotion_manager gate (LAUNCH_ALIGN
  only) -> /cmd_vel/launch -> twist_mux -> locomotion_manager -> robot
mission_nav's packages run unchanged with their shipped config; the robot
output goes to a test topic that the simulated robot (sim_robot.py) follows.
Needs twist_mux and lite3_locomotion installed. Run with ROS_LOCALHOST_ONLY=1
and a ROS_DOMAIN_ID no live system uses.
"""

import json
import os
import sys
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import launch
from launch.actions import ExecuteProcess
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import LaunchStatus, MissionState
from lite3_launch_seq import contract_qos
import pytest
import rclpy
from std_msgs.msg import Bool, Float64, String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_robot  # noqa: E402

ROBOT_TOPIC = '/launchtest/cmd_vel'
CONFIG = os.path.join(get_package_share_directory('lite3_launch_seq'),
                      'config', 'launch_seq.yaml')
S = MissionState
L = LaunchStatus


def _loco(name):
    return os.path.join(get_package_share_directory('lite3_locomotion'),
                        'config', name)


@pytest.mark.rostest
def generate_test_description():
    """Launch align_node, twist_mux, locomotion_manager and the sim robot."""
    mux = launch_ros.actions.Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        parameters=[_loco('twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel/mux')], output='screen')
    manager = launch_ros.actions.Node(
        package='lite3_locomotion', executable='locomotion_manager_node',
        parameters=[_loco('locomotion.yaml'),
                    {'robot_output_enabled': True,
                     'robot_cmd_topic': ROBOT_TOPIC,
                     'gait_cmd_topic': '/launchtest/simple_cmd'}],
        output='screen')
    align = launch_ros.actions.Node(
        package='lite3_launch_seq', executable='align_node',
        name='align_node', parameters=[CONFIG], output='screen')
    sim = ExecuteProcess(
        cmd=[sys.executable, os.path.join(HERE, 'sim_robot.py'),
             '--robot-topic', ROBOT_TOPIC], output='screen')
    return launch.LaunchDescription([
        mux, manager, align, sim, launch_testing.actions.ReadyToTest()])


class TestClosedLoop(unittest.TestCase):
    """Scenarios run one after another, each from a fresh entry."""

    @classmethod
    def setUpClass(cls):
        """Create the probe node."""
        rclpy.init()
        n = cls.node = rclpy.create_node('closed_loop_probe')
        cls.status, cls.robot, cls.yaw = [], [], [0.0]
        n.create_subscription(L, '/launch_seq/status',
                              lambda m: cls.status.append((time.monotonic(),
                                                           m)),
                              contract_qos.LAUNCH_STATUS)
        n.create_subscription(Twist, ROBOT_TOPIC,
                              lambda m: cls.robot.append((time.monotonic(),
                                                          m)), 10)
        n.create_subscription(Float64, '/sim/yaw_deg',
                              lambda m: cls.yaw.__setitem__(0, m.data), 10)
        cls.pub_state = n.create_publisher(MissionState, '/mission/state',
                                           contract_qos.MISSION_STATE)
        cls.pub_lock = n.create_publisher(Bool, '/mission_nav/pause', 10)
        cls.pub_reset = n.create_publisher(String, '/sim/reset', 10)
        cls.next_lock = 0.0

    @classmethod
    def tearDownClass(cls):
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin(self, seconds, until=None):
        """Spin, keeping the pause lock released; stop early on until()."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if time.monotonic() >= self.next_lock:
                self.pub_lock.publish(Bool(data=False))
                type(self).next_lock = time.monotonic() + 0.5
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if until is not None and until():
                return True
        return False

    def _state(self, s):
        m = MissionState()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.state = s
        self.pub_state.publish(m)

    def _start(self, **sim):
        """Leave LAUNCH_ALIGN, reset the sim, settle, enter; return t0."""
        self._state(S.STATE_FINISHING)
        self._spin(1.5)
        self.pub_reset.publish(String(data=json.dumps(sim)))
        self._spin(1.5)
        self.status.clear()
        self.robot.clear()
        self._state(S.STATE_LAUNCH_ALIGN)
        return time.monotonic()

    def _latest(self):
        return self.status[-1][1].status if self.status else None

    def _ball_x(self, bearing_deg):
        return 320.0 - (bearing_deg - self.yaw[0]) / sim_robot.DEG_PER_PX

    def test_a1_aligns_from_each_side(self):
        """P2-A1: ALIGNED within 15 s from -30, +8 and +30 deg."""
        for bearing in (-30.0, 8.0, 30.0):
            t0 = self._start(bearing_deg=bearing, ball_radius=20.0)
            done = self._spin(20.0, lambda: self._latest() in (L.STATUS_ALIGNED,
                                                               L.STATUS_FAILED))
            self.assertTrue(done, f'bearing {bearing}: no result in 20 s')
            t_end = next(t for t, m in self.status
                         if m.status in (L.STATUS_ALIGNED, L.STATUS_FAILED))
            self.assertEqual(self._latest(), L.STATUS_ALIGNED,
                             f'bearing {bearing}: '
                             f'{self.status[-1][1].reason}')
            self.assertLessEqual(t_end - t0, 15.0, f'bearing {bearing}')
            self._spin(1.0)     # let the robot settle after the zero burst
            self.assertLessEqual(abs(self._ball_x(bearing) - 320.0), 12.0,
                                 f'bearing {bearing}: ball not centred')
            self.assertLessEqual(abs(self.yaw[0]), 60.0)
            for _, m in self.robot:
                self.assertEqual((m.linear.x, m.linear.y, m.linear.z,
                                  m.angular.x, m.angular.y), (0.0,) * 5)
                self.assertLessEqual(abs(m.angular.z), 0.3 + 1e-6)
            self.assertTrue(any(abs(m.angular.z) > 0.0 for _, m in
                                self.robot) or abs(bearing) < 2,
                            'the robot never turned')

    def test_a2_hidden_ball_fails_still(self):
        """P2-A2: no ball: SEARCHING, no motion, FAILED at 30 s."""
        t0 = self._start(bearing_deg=0.0, hide_ball=True)
        done = self._spin(34.0, lambda: self._latest() == L.STATUS_FAILED)
        self.assertTrue(done, 'not FAILED within 34 s')
        t_fail = next(t for t, m in self.status
                      if m.status == L.STATUS_FAILED)
        self.assertGreaterEqual(t_fail - t0, 29.0)
        self.assertLessEqual(t_fail - t0, 31.5)
        seen = {m.status for _, m in self.status}
        self.assertNotIn(L.STATUS_ALIGNING, seen)
        self.assertTrue(all(abs(m.angular.z) < 1e-9 for _, m in self.robot),
                        'the robot moved with no ball')
        self.assertLess(abs(self.yaw[0]), 0.5)

    def test_a3_leaving_stops_the_robot(self):
        """P2-A3: leaving LAUNCH_ALIGN mid-turn stops the robot in 0.5 s."""
        self._start(bearing_deg=-30.0, ball_radius=20.0)
        turning = self._spin(5.0, lambda: any(abs(m.angular.z) > 0.05
                                              for _, m in self.robot))
        self.assertTrue(turning, 'never started turning')
        self._state(S.STATE_PAUSED)
        t_leave = time.monotonic()
        self._spin(2.0)
        late = [t for t, m in self.robot
                if t > t_leave + 0.5 and abs(m.angular.z) > 1e-9]
        self.assertEqual(late, [], 'robot still commanded 0.5 s after '
                                   'leaving LAUNCH_ALIGN')
        idle = [t for t, m in self.status
                if t > t_leave and m.status == L.STATUS_IDLE]
        self.assertTrue(idle and idle[0] - t_leave <= 0.5,
                        'launch_seq not IDLE within 0.5 s')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Everything exits cleanly."""

    def test_exit_codes(self, proc_info):
        """All processes exit with 0 or a signal."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
