"""
Closed-loop exploration in the real lab map with Gazebo-rendered sensors.

As test_p3_sim_explore_lab_3d (real lab map, lab terrain and stairs, height
slice, AI gait response), but Gazebo renders the lidar (Mid-360 field of
view on the real mount) and the ToF from the same height world
(gz_world.py), with the robot moved kinematically to the fake robot's true
pose. The lab props (test/props/arena_lab.yaml: survivor prints, QR codes,
a hazard sign, two floor boxes as obstacles) and the front camera are on,
so the whole simulated sensor set runs. Checks as for arena_lab.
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
                                            'arena_lab_real.yaml'),
             'FAKE_ROBOT_PROPS': os.path.join(HERE, 'props', 'arena_lab.yaml')}


@pytest.mark.rostest
def generate_test_description():
    """Launch Gazebo, the fake robot (real map) and mission_nav."""
    return sim_description(ARENA, final_cell=FINAL, allowed=ALLOWED,
                           keepout=KEEPOUT, robot_env=ROBOT_ENV,
                           slice_on=True, gz=True, gz_camera=True)


class TestExploreLabGz(unittest.TestCase):
    """Run exploration with Gazebo sensing."""

    def test_explore_lab_gz(self, proc_info):
        """Passes every allowed cell, keeps out of the stairs."""
        run_and_check(self, ARENA, check_first_goal=False,
                      required=ALLOWED, final_cell=FINAL, keepout=KEEPOUT)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
