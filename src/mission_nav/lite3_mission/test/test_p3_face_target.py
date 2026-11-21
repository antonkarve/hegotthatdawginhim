"""
APPROACH detour to a point ends facing the point (Nav2 Spin).

Nav2's goal checker ignores heading (yaw_goal_tolerance 6.3 rad), so mission
control turns on the spot after arrival. Stand-ins as in test_p3_attention;
static TF puts the robot at the arena origin facing +x, so a point at
(0, 1.5) needs a turn of about +90 deg.
"""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import AttentionRequest, MissionState
import pytest
import rclpy
from test_p3_attention import Stubs

S = MissionState


def _share(*p):
    return os.path.join(get_package_share_directory('lite3_mission'), *p)


@pytest.mark.rostest
def generate_test_description():
    """Launch mission control and static TF."""
    arena_yaml = os.path.join(get_package_share_directory('lite3_bringup'),
                              'config', 'arena.yaml')
    tf = [('map', 'arena'), ('map', 'base_footprint')]
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='lite3_mission', executable='mission_control_node',
            parameters=[_share('config', 'mission_nav.yaml'),
                        {'arena_yaml_path': arena_yaml}],
            output='screen'),
        *[launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'tf_{child}',
            arguments=['--frame-id', parent, '--child-frame-id', child])
          for parent, child in tf],
        launch_testing.actions.ReadyToTest(),
    ])


class TestFaceTarget(unittest.TestCase):
    """APPROACH to a point: reach, turn to face it, resume exploring."""

    @classmethod
    def setUpClass(cls):
        """Start the stubs."""
        rclpy.init()
        cls.s = Stubs()

    @classmethod
    def tearDownClass(cls):
        """Stop the stubs."""
        cls.s.close()
        rclpy.shutdown()

    def test_face_after_approach(self, proc_info):
        """A reached APPROACH detour ends with a Spin towards the point."""
        s = self.s
        self.assertTrue(s.wait(lambda: S.STATE_PAUSED in s.states))
        ok = False
        end = time.monotonic() + 30.0
        while not ok and time.monotonic() < end:
            res = s.call(s.start)
            ok = res is not None and res.success
            if not ok:
                time.sleep(1.0)
        self.assertTrue(ok, 'start refused')
        self.assertTrue(s.wait(lambda: len(s.goals) >= 1))

        s.request(1, AttentionRequest.TYPE_APPROACH, (0, 1), point=(0.0, 1.5))
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_APPROACHING))
        self.assertTrue(s.wait(lambda: len(s.goals) >= 2))
        self.assertEqual(s.spins, [])

        s.release.set()                            # Nav2 reaches the goal
        self.assertTrue(s.wait(lambda: len(s.spins) >= 1),
                        'no Spin after the APPROACH detour')
        self.assertAlmostEqual(s.spins[0], math.pi / 2, places=2)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))
        self.assertEqual(s.states[-3:], [S.STATE_EXPLORING,
                                         S.STATE_APPROACHING,
                                         S.STATE_EXPLORING])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """Every node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
