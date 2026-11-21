"""
Lab mock arena with AI-gait odometry error, corrected by scan odometry.

As test_p3_sim_explore_lab, plus the fake robot's AI-gait leg-odometry error
(FAKE_ROBOT_ODOM=ai), which alone makes exploration fail, and odom_bridge in
odom_source "scan" (position from scan matching, core/scan_odom.py). Passes
if the scan odometry restores exploration: every allowed cell passed, no
collision, never in the stairs cell.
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
FINAL = (1, 2)
ROBOT_ENV = {'FAKE_ROBOT_GAIT': 'ai', 'FAKE_ROBOT_ODOM': 'ai',
             'FAKE_ROBOT_SEED': '1'}


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot (AI models) and mission_nav (scan odometry)."""
    return sim_description(ARENA, final_cell=FINAL, allowed=ALLOWED,
                           keepout=KEEPOUT, robot_env=ROBOT_ENV,
                           odom_source='scan')


class TestExploreLabScanOdom(unittest.TestCase):
    """Run exploration of the lab arena with corrupted leg odometry."""

    def test_explore_lab_scan_odom(self, proc_info):
        """Scan odometry restores exploration under AI-gait odometry."""
        run_and_check(self, ARENA, check_first_goal=False,
                      required=ALLOWED, final_cell=FINAL, keepout=KEEPOUT)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
