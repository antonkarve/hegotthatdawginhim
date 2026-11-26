"""
Mission control: the whole run in the terrain gait (owner, 2026-11-27).

With terrain_gait_whole_run (rr up hi_step_run:=true) the terrain gait (RUG
high step) is requested at the start and nothing switches back to the
ordinary gait: not without terrain cells, and not after one. Stand-ins as in
test_mission_flow_terrain_gait.py.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from test_mission_flow_terrain_gait import G, PITCH, S, SETTLE_S, Stubs


def _share(*p):
    return os.path.join(get_package_share_directory('lite3_mission'), *p)


@pytest.mark.rostest
def generate_test_description():
    """Launch mission control with the whole run in the terrain gait."""
    arena_yaml = os.path.join(get_package_share_directory('lite3_bringup'),
                              'config', 'arena.yaml')
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='lite3_mission', executable='mission_control_node',
            parameters=[_share('config', 'mission_nav.yaml'),
                        {'arena_yaml_path': arena_yaml,
                         'terrain_gait_whole_run': True,
                         'start_gait_settle_s': SETTLE_S,
                         'gait_stop_hold_s': SETTLE_S,
                         'gait_settle_s': SETTLE_S}],
            output='screen'),
        launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--frame-id', 'map', '--child-frame-id', 'arena']),
        launch_testing.actions.ReadyToTest(),
    ])


class TestHiStepRun(unittest.TestCase):
    """Goals across flat floor and a terrain cell, one gait throughout."""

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

    def test_terrain_gait_from_the_start_and_kept(self):
        """The terrain gait at the start; no other gait request."""
        s = self.s
        s.publish_map(prop_in_3_0=False)
        s.goals = [(2 * PITCH, 0.0), (3 * PITCH, 0.0), (4 * PITCH, 0.0)]
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(lambda: len(s.nav_goals) == 1), 'no goal')
        self.assertEqual(s.gaits, [G.GAIT_TERRAIN])
        for k, x in enumerate((2 * PITCH, 3 * PITCH, 4 * PITCH)):
            s.walk_to(x)
            s.reach.set()
            if k < 2:
                self.assertTrue(s.wait(lambda: len(s.nav_goals) == k + 2),
                                f'goal {k + 2} not sent')
        time.sleep(2.0)
        self.assertEqual(s.gaits, [G.GAIT_TERRAIN], 'gait requested again')
        self.assertEqual(s.nav_cancelled, 0)
        self.assertEqual(set(s.states), {S.STATE_PAUSED, S.STATE_EXPLORING})


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
