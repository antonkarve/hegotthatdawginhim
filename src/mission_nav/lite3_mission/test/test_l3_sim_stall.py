"""
Overnight plan L3: exploration ended short, the way cleared, rr go (arena_a).

Boxes fill cells (1, 1) and (1, -1) from the start (/sim/block): the robot
can only reach the first column, and exploration ends short with the cells
beyond seen but not reached (as in run4 and run7). The boxes are then taken
away, the robot is given a few seconds to see the cleared cells, and the
operator types rr go (plans/CONTINGENCIES.md, case 4): mission control asks
exploration to retry (OUTCOME_RETRY), exploration resumes from the current
map and the run completes: every required cell passed, no collision, the
final cell found.
"""

import unittest

import arenas
from contingency_sim import check_run, ContingencyRecord
import launch_testing
import launch_testing.asserts
import pytest
from sim_helpers import RUN_LIMIT_S, sim_description
from std_msgs.msg import Int32MultiArray

ARENA = 'arena_a'
BLOCKED = [(1, 1), (1, -1)]
CLEAR_LOOK_S = 8.0          # after the boxes are gone, before rr go


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot and mission_nav."""
    return sim_description(ARENA)


class TestStall(unittest.TestCase):
    """Ended short behind boxes; boxes removed; go; exploration completes."""

    def test_ended_short_then_go(self, proc_info):
        """The cells behind the boxes are reached after rr go."""
        spec = getattr(arenas, ARENA)()
        rec = ContingencyRecord()
        block_pub = rec.node.create_publisher(Int32MultiArray, '/sim/block',
                                              10)

        def block(cells):
            msg = Int32MultiArray(data=[v for c in cells for v in c])
            for _ in range(5):
                block_pub.publish(msg)
                rec.spin(0.2)

        try:
            rec.spin(3.0)
            block(BLOCKED)
            rec.start()
            short_end = rec.run_until_paused(RUN_LIMIT_S)
            self.assertIsNotNone(short_end, 'exploration did not end')
            self.assertFalse(rec.finished_in_final)
            before = set(rec.passed)
            print(f'stall: ended short with passed {sorted(before)}')
            self.assertFalse(set(BLOCKED) & before, 'reached a blocked cell')
            block([])
            rec.spin(CLEAR_LOOK_S)
            rec.resume()
            t_end = rec.run_until_paused(RUN_LIMIT_S)
            rec.spin(2.0)
        finally:
            rec.close()
        self.assertTrue(set(BLOCKED) <= rec.passed,
                        f'cells behind the boxes not reached: {rec.passed}')
        check_run(self, rec, spec, t_end, 'stall')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
