"""
Goals failed by a stale robot pose are retried (overnight plan D2).

run7 (2026-11-26): odom -> base_footprint arrived 7 to 14 s late, Nav2
failed every goal ("extrapolation into the future", "Controller patience
exceeded") and exploration wrote the cells off although they were open.
Here the fake robot's leg odometry stops for 130 s, 20 s after the
robot first moves (FAKE_ROBOT_ODOM_GAP), so the pose transform
goes stale in the middle of exploration: longer than Nav2's own recovery
(the behaviour tree's retries and recoveries keep a goal alive for about
2 minutes: 15, 45 and 100 s gaps were ridden out, 2026-11-26).

The goal out when the odometry stops fails after about 116 s; for the rest
of the gap exploration gives no goal (WAIT: no new goal on a stale pose),
which stays below mission control's 30 s limit with this gap.

Checked: at least one goal failed for a stale pose and was put off rather
than counted against its cell, exploration held new goals while the pose was
stale, and the run still covers every cell, ends in the final cell, with no
collision (the usual exploration checks).
"""

import unittest

import launch_testing
import launch_testing.asserts
import pytest
from rcl_interfaces.msg import Log
from sim_checks import run_and_check
from sim_helpers import RUN_LIMIT_S, sim_description

ARENA = 'arena_c'
ODOM_GAP = '20 130'                 # after 20 s of motion, for 130 s
LOG_WARN = 30                       # rcl_interfaces/Log WARN


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot with a leg odometry gap, and mission_nav."""
    return sim_description(ARENA, robot_env={'FAKE_ROBOT_ODOM_GAP': ODOM_GAP})


class TestStalePose(unittest.TestCase):
    """Explore through a period of stale pose."""

    def test_explore_through_stale_pose(self, proc_info):
        """Failed goals are retried and every cell is still reached."""
        lines = []

        def listen(rec):
            rec.node.create_subscription(
                Log, '/rosout',
                lambda m: lines.append(m.msg) if m.name == 'exploration'
                and m.level >= LOG_WARN else None, 200)

        gap_s = float(ODOM_GAP.split()[1])
        run_and_check(self, ARENA, check_first_goal=False, on_record=listen,
                      limit_s=RUN_LIMIT_S + gap_s)
        failed = [m for m in lines if 'failed:' in m]
        for m in failed:
            print(f'{ARENA}: {m}')
        self.assertTrue(any('stale pose' in m and 'tried again later' in m
                            for m in failed), failed)
        self.assertTrue(any('no new goal until it is fresh' in m
                            for m in lines), lines)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
