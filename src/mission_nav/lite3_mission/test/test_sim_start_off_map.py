"""
Start-up with the robot just off the map (2026-11-24, runs 1 and 3).

On the robot the height slice has returns only ahead and to the sides, so
the start-up map begins at the robot. In runs 1 and 3 the robot then
shuffled about 4 cm backwards at the mode and gait changes before the
start, stood off the map, and the run ended "exploration not ready for
30 s". Here the fake robot's scan covers the front 140 degrees
(FAKE_ROBOT_SCAN_FOV_DEG; run 1 had returns from -69 to +62 degrees) and
the robot shuffles 0.04 m backwards once the arena frame exists.

Checked: the robot really stands behind the first column of the map when
the start is called; exploration then gives goals and the robot passes a
second cell, with no fault and no collision. Whether the whole arena is
covered is the business of the exploration tests, not of this one.
"""

import unittest

import arenas
from geometry_msgs.msg import Pose2D
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
import pytest
from sim_helpers import cell_of, sim_description, SimRecord

ARENA = 'arena_c'
SHUFFLE_M = 0.04
SECOND_CELL_LIMIT_S = 120.0


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot with a front-only scan, and mission_nav."""
    return sim_description(
        ARENA, robot_env={'FAKE_ROBOT_SCAN_FOV_DEG': '140'})


class TestStartOffMap(unittest.TestCase):
    """Shuffle back off the start-up map, then start."""

    def test_explores_from_off_the_map(self, proc_info):
        """Exploration plans from the map edge and the robot moves on."""
        spec = getattr(arenas, ARENA)()
        rec = SimRecord()
        try:
            nudge = rec.node.create_publisher(Pose2D, '/sim/nudge', 10)
            rec.wait_for(lambda: rec.arena_tfs and rec.map is not None
                         and rec.poses, 60.0, 'arena frame and map')
            x0 = rec.poses[-1][0]
            rec.wait_for(lambda: nudge.get_subscription_count() > 0, 10.0,
                         'fake robot listening for the shuffle')
            nudge.publish(Pose2D(x=-SHUFFLE_M))
            rec.wait_for(lambda: rec.poses[-1][0] < x0 - SHUFFLE_M + 0.005,
                         10.0, 'shuffle')
            rec.spin(3.0)                  # a map update after the shuffle
            x, edge = rec.poses[-1][0], rec.map_bounds()[0]
            print(f'{ARENA}: robot x {x:.3f}, map begins at x {edge:.3f}')
            # The situation of runs 1 and 3: behind the map's first column.
            self.assertLess(x, edge)
            rec.start()
            rec.wait_for(lambda: len(rec.passed) >= 2, SECOND_CELL_LIMIT_S,
                         'a second cell passed')
            rec.spin(1.0)
        finally:
            states = [s for _, s in rec.states]
            print(f'{ARENA}: passed {sorted(rec.passed)}, collisions '
                  f'{rec.collisions}, states {states}')
            rec.close()
        # No fault on the way: started once and still exploring.
        self.assertEqual(states[-1], MissionState.STATE_EXPLORING)
        self.assertEqual(states.count(MissionState.STATE_PAUSED), 1)
        self.assertEqual(rec.collisions, 0)
        visited = {cell_of(x, y) for x, y in rec.poses}
        self.assertEqual(visited - set(spec.cells), set(),
                         'robot left the layout')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
