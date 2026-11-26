"""
P2 gates G2, G6, G8: twist_mux plus locomotion_manager end to end.

twist_mux and locomotion_manager run with their package configs; robot output
is enabled but redirected to test-only topic names, so nothing reaches a real
robot. A probe node plays the velocity sources, the pause lock and odometry.
"""

import math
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
from lite3_mission_nav_interfaces.srv import SetGait
from nav_msgs.msg import Odometry
import pytest
import rclpy
from std_msgs.msg import Bool
from transfer_interfaces.msg import MotionSimpleCMD

ROBOT_TOPIC = '/p2test/cmd_vel'
GAIT_TOPIC = '/p2test/simple_cmd'
NORMAL_CODE = 0x21010401      # locomotion.yaml normal_gait_code (RUG general, 2026-11-27)
TERRAIN_CODE = 0x21010407
MOVING_MODE = 0x21010D06
PUBLISH_PERIOD_S = 0.05
LOCK_PERIOD_S = 0.5
LOCK_TIMEOUT_S = 3.0           # twist_mux.yaml
WATCHDOG_S = 0.3               # locomotion.yaml
MUX_TIMEOUT_S = 0.5            # twist_mux.yaml
MAX_LINEAR = 0.3               # locomotion.yaml
STOPPED_HOLD_S = 0.5           # locomotion.yaml
SETTLE_S = 1.5
CHECK_WINDOW_S = 2.0          # observation time after each deadline
SERVICE_TIMEOUT_S = 5.0
STARTUP_TIMEOUT_S = 15.0


def _config(package, name):
    return os.path.join(get_package_share_directory(package), 'config', name)


@pytest.mark.rostest
def generate_test_description():
    """Launch twist_mux and locomotion_manager with robot output redirected."""
    mux = launch_ros.actions.Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        parameters=[_config('lite3_locomotion', 'twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel/mux')], output='screen')
    manager = launch_ros.actions.Node(
        package='lite3_locomotion', executable='locomotion_manager_node',
        parameters=[_config('lite3_locomotion', 'locomotion.yaml'),
                    {'robot_output_enabled': True,
                     # No arena pose in this test: the start-cell rule
                     # (test_start_no_reverse.py) would refuse the backward
                     # commands these gate tests use.
                     'start_no_reverse': False,
                     'robot_cmd_topic': ROBOT_TOPIC,
                     'gait_cmd_topic': GAIT_TOPIC}],
        output='screen')
    return launch.LaunchDescription([
        mux, manager, launch_testing.actions.ReadyToTest()])


def _twist(vx, wz=0.0):
    msg = Twist()
    msg.linear.x, msg.angular.z = vx, wz
    return msg


class TestMux(unittest.TestCase):
    """Velocity sources, lock, watchdog and gait requests."""

    @classmethod
    def setUpClass(cls):
        """Create the probe and wait for the robot output stream."""
        rclpy.init()
        cls.node = rclpy.create_node('p2_mux_probe')
        cls.pubs = {name: cls.node.create_publisher(Twist, topic, 10)
                    for name, topic in [('nav', '/cmd_vel/nav'),
                                        ('behaviour', '/cmd_vel/behaviour'),
                                        ('teleop', '/cmd_vel/teleop')]}
        cls.lock_pub = cls.node.create_publisher(Bool, '/mission_nav/pause', 10)
        cls.odom_pub = cls.node.create_publisher(
            Odometry, '/mission_nav/odom', 10)
        cls.odom_x = 0.0
        cls.out = []
        cls.codes = []
        cls.node.create_subscription(
            Twist, ROBOT_TOPIC,
            lambda m: cls.out.append((time.monotonic(), m)), 10)
        cls.node.create_subscription(
            MotionSimpleCMD, GAIT_TOPIC, lambda m: cls.codes.append(m), 10)
        cls.gait = cls.node.create_client(SetGait, '/mission_nav/set_gait')
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        while not cls.out and time.monotonic() < deadline:
            rclpy.spin_once(cls.node, timeout_sec=0.05)
        assert cls.out, 'no robot output stream from locomotion_manager'

    @classmethod
    def tearDownClass(cls):
        """Shut the probe down."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def _run(self, duration_s, sources=None, lock=False, send_lock=True,
             odom_speed=0.0):
        """Spin for duration_s while publishing sources, lock and odometry."""
        sources = sources or {}
        end = time.monotonic() + duration_s
        next_pub = next_lock = 0.0
        last = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_pub:
                for name, msg in sources.items():
                    self.pubs[name].publish(msg)
                # The manager judges motion from pose change (the robot's
                # twist holds its last value), so the pose moves at
                # odom_speed; the twist field is filled as the robot does.
                type(self).odom_x += odom_speed * (now - last)
                last = now
                odom = Odometry()
                odom.pose.pose.position.x = type(self).odom_x
                odom.twist.twist.linear.x = odom_speed
                self.odom_pub.publish(odom)
                next_pub = now + PUBLISH_PERIOD_S
            if send_lock and now >= next_lock:
                self.lock_pub.publish(Bool(data=lock))
                next_lock = now + LOCK_PERIOD_S
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def _settle(self):
        self._run(SETTLE_S)

    def _last_vx(self):
        return self.out[-1][1].linear.x

    def _call(self, gait):
        self.assertTrue(self.gait.wait_for_service(SERVICE_TIMEOUT_S))
        future = self.gait.call_async(SetGait.Request(gait=gait))
        end = time.monotonic() + SERVICE_TIMEOUT_S
        while not future.done() and time.monotonic() < end:
            self._run(0.05)
        self.assertTrue(future.done(), 'set_gait timed out')
        return future.result()

    def test_a_priority_order(self):
        """Behaviour beats nav; teleop beats behaviour (G2)."""
        self._settle()
        self._run(1.0, {'nav': _twist(0.1), 'behaviour': _twist(0.2)})
        self.assertAlmostEqual(self._last_vx(), 0.2)
        self._run(1.0, {'nav': _twist(0.1), 'behaviour': _twist(0.2),
                        'teleop': _twist(-0.05)})
        self.assertAlmostEqual(self._last_vx(), -0.05)

    def test_b_clamp_end_to_end(self):
        """A command above the limit reaches the robot clamped (G2)."""
        self._settle()
        self._run(1.0, {'nav': _twist(1.0, 2.0)})
        msg = self.out[-1][1]
        self.assertAlmostEqual(msg.linear.x, MAX_LINEAR)
        self.assertAlmostEqual(msg.angular.z, 0.5)

    def test_c_lock_blocks_all(self):
        """With the lock set, every source is blocked (G2)."""
        self._settle()
        self._run(1.5, {'nav': _twist(0.1), 'behaviour': _twist(0.2),
                        'teleop': _twist(0.25)}, lock=True)
        self.assertEqual(self._last_vx(), 0.0)

    def test_d_watchdog_zero_after_input_loss(self):
        """Output is zero within the watchdog after the source stops (G2)."""
        self._settle()
        self._run(1.0, {'nav': _twist(0.2)})
        self.assertAlmostEqual(self._last_vx(), 0.2)
        stop = time.monotonic()
        deadline = stop + WATCHDOG_S + 0.1
        self._run(WATCHDOG_S + 0.1 + CHECK_WINDOW_S)
        late = [m.linear.x for t, m in self.out if t > deadline]
        self.assertTrue(late)
        self.assertTrue(all(v == 0.0 for v in late),
                        'non-zero output after the watchdog')

    def test_e_lock_timeout_engages(self):
        """If the lock publisher goes silent, the lock engages (G6)."""
        self._settle()
        self._run(1.0, {'nav': _twist(0.2)})
        self.assertAlmostEqual(self._last_vx(), 0.2)
        silent = time.monotonic()
        deadline = silent + LOCK_TIMEOUT_S + WATCHDOG_S + 0.5
        self._run(LOCK_TIMEOUT_S + WATCHDOG_S + 0.5 + CHECK_WINDOW_S,
                  {'nav': _twist(0.2)}, send_lock=False)
        late = [m.linear.x for t, m in self.out if t > deadline]
        self.assertTrue(late)
        self.assertTrue(all(v == 0.0 for v in late),
                        'output not zero after the lock timeout')
        self._run(1.0)   # lock publisher back, releasing the lock

    def test_f_gait_refused_while_moving(self):
        """set_gait answers not_stopped while commanded or measured moving (G8)."""
        self._settle()
        self.codes.clear()
        self._run(0.5, {'nav': _twist(0.2)})
        sources = {'nav': _twist(0.2)}
        self.assertTrue(self.gait.wait_for_service(SERVICE_TIMEOUT_S))
        future = self.gait.call_async(SetGait.Request(gait=SetGait.Request.GAIT_NORMAL))
        end = time.monotonic() + SERVICE_TIMEOUT_S
        while not future.done() and time.monotonic() < end:
            self._run(0.05, sources)
        res = future.result()
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'not_stopped')
        self._run(0.5, odom_speed=0.2)     # no command, but measured motion
        res = self._call(SetGait.Request.GAIT_NORMAL)
        self.assertEqual(res.error, 'not_stopped')
        self.assertEqual(self.codes, [])

    def test_g_gait_codes_when_stopped(self):
        """Once stopped, NORMAL and TERRAIN send their codes; STAIRS does not (G8)."""
        self._run(STOPPED_HOLD_S + MUX_TIMEOUT_S + 1.0)
        self.codes.clear()
        res = self._call(SetGait.Request.GAIT_TERRAIN)
        self.assertTrue(res.success, res.error)
        res = self._call(SetGait.Request.GAIT_NORMAL)
        self.assertTrue(res.success, res.error)
        res = self._call(SetGait.Request.GAIT_STAIRS)
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'not_supported')
        self._run(0.5)
        self.assertEqual([(c.cmd_code, c.size, c.type) for c in self.codes],
                         [(TERRAIN_CODE, 0, 0), (NORMAL_CODE, 0, 0)])
        self.assertNotIn(MOVING_MODE, [c.cmd_code for c in self.codes])

    def test_h_output_values_finite(self):
        """Every streamed command is finite."""
        self.assertTrue(all(math.isfinite(m.linear.x) and
                            math.isfinite(m.angular.z) for _, m in self.out))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Both processes exit cleanly."""

    def test_exit_codes(self, proc_info):
        """twist_mux and locomotion_manager exit with code 0."""
        launch_testing.asserts.assertExitCodes(proc_info)
