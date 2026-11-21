"""
Closed-loop exploration in the real lab arena map.

As test_p3_sim_explore_lab, but the fake robot's world is the map of the
real 20 Nov lab arena (test/maps/arena_lab_real.yaml: the lidar-odometry
SLAM map of the 2026-11-21 AI walk, aligned to the cell grid with
tools/map_to_arena.py): real wall positions, gaps, props and clutter
outside. AI gait response on. Checks as for arena_lab.
"""

import os
import unittest

import launch_testing
import launch_testing.asserts
import pytest
from sim_checks import run_and_check
from sim_helpers import HERE, sim_description

ARENA = 'arena_lab'
ALLOWED = [(0, 0), (1, 0), (1, 1), (0, 1), (1, 2)]
KEEPOUT = [(0, 2)]
FINAL = (1, 2)
ROBOT_ENV = {'FAKE_ROBOT_GAIT': 'ai', 'FAKE_ROBOT_SEED': '1',
             'FAKE_ROBOT_MAP': os.path.join(HERE, 'maps',
                                            'arena_lab_real.yaml')}


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot in the real map and mission_nav."""
    return sim_description(ARENA, final_cell=FINAL, allowed=ALLOWED,
                           keepout=KEEPOUT, robot_env=ROBOT_ENV)


class TestExploreLabReal(unittest.TestCase):
    """Run exploration in the real lab arena map."""

    def test_explore_lab_real(self, proc_info):
        """Passes every allowed cell, keeps out of the stairs."""
        run_and_check(self, ARENA, check_first_goal=False,
                      required=ALLOWED, final_cell=FINAL, keepout=KEEPOUT)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
