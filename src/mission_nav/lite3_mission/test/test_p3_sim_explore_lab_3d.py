"""
Closed-loop exploration in the real lab map with 3D sensing.

As test_p3_sim_explore_lab_real (the real lab map as the world), plus
heights (world3d.py: 0.56 m walls, the lab terrain in (1, 0) and (1, 1),
the stairs in (0, 2)): the fake robot stands on the terrain (IMU tilt) and
publishes a 3D /livox/points cloud from the real lidar mount, so the
odom_bridge tilt, the height slice (0.20-0.40 m) and SLAM run as on the
robot. AI gait response on. Checks as for arena_lab.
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
             'FAKE_ROBOT_3D': 'lab',
             'FAKE_ROBOT_MAP': os.path.join(HERE, 'maps',
                                            'arena_lab_real.yaml')}


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot (3D, real map) and mission_nav with the slice."""
    return sim_description(ARENA, final_cell=FINAL, allowed=ALLOWED,
                           keepout=KEEPOUT, robot_env=ROBOT_ENV,
                           slice_on=True)


class TestExploreLab3d(unittest.TestCase):
    """Run exploration with 3D sensing."""

    def test_explore_lab_3d(self, proc_info):
        """Passes every allowed cell, keeps out of the stairs."""
        run_and_check(self, ARENA, check_first_goal=False,
                      required=ALLOWED, final_cell=FINAL, keepout=KEEPOUT)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
