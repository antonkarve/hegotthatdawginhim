"""
Hard rule: no backward motion in the start cell (owner, 2026-11-26).

Run10 and run11: Nav2's back-up recovery reversed the robot 0.30 m from its
start pose into the wall behind. twist_mux and locomotion_manager run with
their package configs, robot output redirected to a test-only topic; a
probe plays Nav2's and teleop's sources, the pause lock and the robot's
pose as TF arena -> base_footprint.

Expected: a backward command from any source gives zero forward speed while
the robot's cell is not known and while it is in the start cell (0, 0); the
sideways and turning parts pass; forward commands pass; in another cell the
backward command passes.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster

ROBOT_TOPIC = '/noreverse/cmd_vel'
GAIT_TOPIC = '/noreverse/simple_cmd'
PERIOD_S = 0.05
LOCK_PERIOD_S = 0.5
STARTUP_TIMEOUT_S = 15.0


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


class TestNoReverse(unittest.TestCase):
    """Backward commands against the robot's cell."""

    @classmethod
    def setUpClass(cls):
        """Create the probe and wait for the robot output stream."""
        rclpy.init()
        n = cls.node = rclpy.create_node('no_reverse_probe')
        cls.pubs = {k: n.create_publisher(Twist, t, 10) for k, t in (
            ('nav', '/cmd_vel/nav'), ('teleop', '/cmd_vel/teleop'),
            ('behaviour', '/cmd_vel/behaviour'))}
        cls.lock_pub = n.create_publisher(Bool, '/mission_nav/pause', 10)
        cls.tf = TransformBroadcaster(n)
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

    def _run(self, duration_s, source=None, cmd=None, pose=None):
        """Publish one source, the lock (off) and the pose; return outputs."""
        t0 = time.monotonic()
        next_pub = next_lock = 0.0
        while time.monotonic() - t0 < duration_s:
            now = time.monotonic()
            if now >= next_pub:
                if source is not None:
                    self.pubs[source].publish(cmd)
                if pose is not None:
                    t = TransformStamped()
                    t.header.stamp = self.node.get_clock().now().to_msg()
                    t.header.frame_id = 'arena'
                    t.child_frame_id = 'base_footprint'
                    t.transform.translation.x = float(pose[0])
                    t.transform.translation.y = float(pose[1])
                    t.transform.rotation.w = 1.0
                    self.tf.sendTransform(t)
                next_pub = now + PERIOD_S
            if now >= next_lock:
                self.lock_pub.publish(Bool(data=False))
                next_lock = now + LOCK_PERIOD_S
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return [m for t, m in self.out if t >= t0 + min(1.0, duration_s / 2)]

    def test_a_refused_while_the_cell_is_not_known(self):
        """No arena pose yet: backward is refused, forward passes."""
        got = self._run(2.0, 'nav', _twist(vx=-0.05))
        self.assertTrue(got)
        self.assertTrue(all(m.linear.x == 0.0 for m in got))
        got = self._run(2.0, 'nav', _twist(vx=0.1))
        self.assertAlmostEqual(got[-1].linear.x, 0.1, places=3)

    def test_b_refused_in_the_start_cell_from_every_source(self):
        """Nav2's back-up, a behaviour, teleop: none reverses at the start."""
        for source in ('nav', 'behaviour', 'teleop'):
            got = self._run(2.0, source, _twist(vx=-0.05, vy=0.05, wz=0.1),
                            pose=(-0.2, 0.1))
            self.assertTrue(got)
            self.assertTrue(all(m.linear.x == 0.0 for m in got), source)
            # Only the backward part is taken out.
            self.assertAlmostEqual(got[-1].linear.y, 0.05, places=3)
            self.assertAlmostEqual(got[-1].angular.z, 0.1, places=3)
        got = self._run(2.0, 'nav', _twist(vx=0.1), pose=(0.0, 0.0))
        self.assertAlmostEqual(got[-1].linear.x, 0.1, places=3)

    def test_c_allowed_in_another_cell(self):
        """Past the start cell, a backward command passes as before."""
        got = self._run(2.5, 'nav', _twist(vx=-0.05), pose=(1.02, 0.0))
        self.assertAlmostEqual(got[-1].linear.x, -0.05, places=3)
        # Back in the start cell it is refused again.
        got = self._run(2.5, 'nav', _twist(vx=-0.05), pose=(0.3, 0.0))
        self.assertTrue(all(m.linear.x == 0.0 for m in got))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
