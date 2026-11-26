"""
launch_seq gate (SPEC 7.3): twist_mux plus locomotion_manager end to end.

As test_p2_mux.py: package configs, robot output redirected to a test-only
topic. A probe plays the mission state, launch_seq's /launch_seq/cmd_vel,
the pause lock and Nav2's source. Expected: launch_seq's command reaches
the robot only in LAUNCH_ALIGN, with angular.z alone, clamped to 0.3 rad/s;
nothing in FINISHING, EXPLORING or MANUAL; zero within the mux timeout once
launch_seq stops, and at once when the state leaves LAUNCH_ALIGN; teleop
still wins.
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
import pytest
import rclpy
from std_msgs.msg import Bool

ROBOT_TOPIC = '/launchtest/cmd_vel'
GAIT_TOPIC = '/launchtest/simple_cmd'
PERIOD_S = 0.05
LOCK_PERIOD_S = 0.5
MAX_YAW = 0.3                  # locomotion.yaml launch_max_angular_rps
MUX_TIMEOUT_S = 0.5            # twist_mux.yaml launch source
STARTUP_TIMEOUT_S = 15.0
S = MissionState


def _config(name):
    return os.path.join(get_package_share_directory('lite3_locomotion'),
                        'config', name)


@pytest.mark.rostest
def generate_test_description():
    """Launch twist_mux and locomotion_manager with robot output redirected."""
    mux = launch_ros.actions.Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        parameters=[_config('twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel/mux')], output='screen')
    manager = launch_ros.actions.Node(
        package='lite3_locomotion', executable='locomotion_manager_node',
        parameters=[_config('locomotion.yaml'),
                    {'robot_output_enabled': True,
                     'robot_cmd_topic': ROBOT_TOPIC,
                     'gait_cmd_topic': GAIT_TOPIC}],
        output='screen')
    return launch.LaunchDescription([
        mux, manager, launch_testing.actions.ReadyToTest()])


def _twist(vx=0.0, vy=0.0, wz=0.0):
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
    return msg


class TestLaunchGate(unittest.TestCase):
    """launch_seq's command against the mission state."""

    @classmethod
    def setUpClass(cls):
        """Create the probe and wait for the robot output stream."""
        rclpy.init()
        n = cls.node = rclpy.create_node('launch_gate_probe')
        cls.state_pub = n.create_publisher(
            MissionState, '/mission/state', contract_qos.MISSION_STATE)
        cls.launch_pub = n.create_publisher(
            Twist, '/launch_seq/cmd_vel', contract_qos.LAUNCH_CMD)
        cls.teleop_pub = n.create_publisher(Twist, '/cmd_vel/teleop', 10)
        cls.lock_pub = n.create_publisher(Bool, '/mission_nav/pause', 10)
        cls.out = []
        n.create_subscription(
            Twist, ROBOT_TOPIC,
            lambda m: cls.out.append((time.monotonic(), m)), 10)
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        while not cls.out and time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=0.05)
        assert cls.out, 'no robot output stream from locomotion_manager'

    @classmethod
    def tearDownClass(cls):
        """Shut the probe down."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def _state(self, state):
        self.state_pub.publish(MissionState(state=state))
        self._run(0.5)

    def _run(self, duration_s, launch=None, teleop=None, lock=False):
        """Spin for duration_s, publishing the sources given and the lock."""
        end = time.monotonic() + duration_s
        next_pub = next_lock = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_pub:
                if launch is not None:
                    self.launch_pub.publish(launch)
                if teleop is not None:
                    self.teleop_pub.publish(teleop)
                next_pub = now + PERIOD_S
            if now >= next_lock:
                self.lock_pub.publish(Bool(data=lock))
                next_lock = now + LOCK_PERIOD_S
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def _since(self, t0):
        return [m for t, m in self.out if t >= t0]

    def _assert_still(self, msgs, why, may_be_silent=False):
        # In MANUAL the manager sends nothing at all (the remote drives).
        if not may_be_silent:
            self.assertTrue(msgs, 'no robot output')
        for m in msgs:
            self.assertEqual((m.linear.x, m.linear.y, m.angular.z),
                             (0.0, 0.0, 0.0), why)

    def test_a_dropped_outside_launch_align(self):
        """FINISHING, EXPLORING, MANUAL: launch_seq's command never passes."""
        for state in (S.STATE_FINISHING, S.STATE_EXPLORING, S.STATE_MANUAL):
            self._state(state)
            t0 = time.monotonic()
            self._run(1.5, launch=_twist(wz=0.2))
            self._assert_still(self._since(t0), f'moved in state {state}',
                               may_be_silent=state == S.STATE_MANUAL)

    def test_b_yaw_only_and_clamped_in_launch_align(self):
        """LAUNCH_ALIGN: angular.z alone, clamped to 0.3 rad/s."""
        self._state(S.STATE_LAUNCH_ALIGN)
        self._run(1.5, launch=_twist(vx=0.2, vy=0.1, wz=0.8))
        last = self.out[-1][1]
        self.assertEqual((last.linear.x, last.linear.y), (0.0, 0.0))
        self.assertAlmostEqual(last.angular.z, MAX_YAW, places=3)
        self._run(1.0, launch=_twist(wz=-0.1))
        self.assertAlmostEqual(self.out[-1][1].angular.z, -0.1, places=3)

    def test_c_stops_when_launch_seq_stops(self):
        """No command for longer than the mux timeout: zero output."""
        self._state(S.STATE_LAUNCH_ALIGN)
        self._run(1.0, launch=_twist(wz=0.2))
        self.assertAlmostEqual(self.out[-1][1].angular.z, 0.2, places=3)
        t0 = time.monotonic()
        self._run(MUX_TIMEOUT_S + 1.0)
        late = [m for t, m in self.out if t >= t0 + MUX_TIMEOUT_S + 0.5]
        self._assert_still(late, 'still turning after launch_seq stopped')

    def test_d_closed_at_once_when_the_state_ends(self):
        """Leaving LAUNCH_ALIGN while commanding: zero within 0.3 s."""
        self._state(S.STATE_LAUNCH_ALIGN)
        self._run(1.0, launch=_twist(wz=0.2))
        self.assertAlmostEqual(self.out[-1][1].angular.z, 0.2, places=3)
        self.state_pub.publish(MissionState(state=S.STATE_FINISHING))
        t0 = time.monotonic()
        self._run(1.5, launch=_twist(wz=0.2))
        self._assert_still([m for t, m in self.out if t >= t0 + 0.3],
                           'turning after LAUNCH_ALIGN ended')

    def test_e_teleop_and_lock_win(self):
        """Teleop beats the launch input; the pause lock blocks it."""
        self._state(S.STATE_LAUNCH_ALIGN)
        self._run(1.0, launch=_twist(wz=0.2), teleop=_twist(wz=-0.15))
        self.assertAlmostEqual(self.out[-1][1].angular.z, -0.15, places=3)
        t0 = time.monotonic()
        self._run(1.5, launch=_twist(wz=0.2), lock=True)
        self._assert_still([m for t, m in self.out if t >= t0 + 0.5],
                           'turning with the lock set')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
