"""
Closed-loop exploration of the lab mock arena with the AI-gait models.

arena_lab (test/arenas.py) with config/arena_lab.yaml's allowed cells and
stairs keepout, and the fake robot's AI-gait response (fake_robot.py, fitted
from the 2026-11-21 AI walk). Checks: every allowed cell passed, no
collision, never inside the stairs cell, the configured final cell.

The AI-gait odometry error (FAKE_ROBOT_ODOM=ai) is not on here: with it,
exploration fails (2026-11-22: goals abort on "collision ahead" as the map
smears), as SLAM on the real AI walk did.
"""

import unittest

import launch_testing
import launch_testing.asserts
import pytest
from sim_checks import run_and_check
from sim_helpers import sim_description

ARENA = 'arena_lab'
ALLOWED = [(0, 0), (1, 0), (1, 1), (0, 1), (1, 2)]
KEEPOUT = [(0, 2)]
FINAL = (1, 2)                       # allowed neighbour of the stairs
ROBOT_ENV = {'FAKE_ROBOT_GAIT': 'ai', 'FAKE_ROBOT_SEED': '1'}


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot (AI gait response) and mission_nav."""
    return sim_description(ARENA, final_cell=FINAL, allowed=ALLOWED,
                           keepout=KEEPOUT, robot_env=ROBOT_ENV)


class TestExploreLab(unittest.TestCase):
    """Run exploration of the lab arena to completion."""

    def test_explore_lab(self, proc_info):
        """Passes every allowed cell, keeps out of the stairs."""
        run_and_check(self, ARENA, check_first_goal=False,
                      required=ALLOWED, final_cell=FINAL, keepout=KEEPOUT)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
