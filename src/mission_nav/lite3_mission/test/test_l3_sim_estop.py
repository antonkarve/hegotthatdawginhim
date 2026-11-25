"""
Overnight plan L3: emergency stop during a run, then go (arena_a).

After three cells, the robot is sat down by the remote (/sim/freeze) for
10 s. As the playbook says (plans/CONTINGENCIES.md, case 1), the operator
types rr stop at once, stands the robot up, then rr go. Exploration must
carry on from where the robot stands, with the map kept, and complete:
every required cell passed, no collision, the final cell found.
"""

import unittest

import arenas
from contingency_sim import ContingencyRecord, check_run
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
import pytest
from sim_helpers import RUN_LIMIT_S, sim_description

ARENA = 'arena_a'
CELLS_BEFORE = 3            # cells passed (start cell not counted) before the stop
FROZEN_S = 10.0
REACTION_S = 2.0            # operator's rr stop after the robot sat down


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot and mission_nav."""
    return sim_description(ARENA)


class TestEmergencyStop(unittest.TestCase):
    """Freeze mid-run, stop, stand up, go; exploration completes."""

    def test_estop_then_go(self, proc_info):
        """Exploration completes after the stop and go."""
        spec = getattr(arenas, ARENA)()
        rec = ContingencyRecord()
        try:
            rec.start()
            rec.wait_for(lambda: len(rec.passed - {(0, 0)}) >= CELLS_BEFORE,
                         120.0, f'{CELLS_BEFORE} cells passed')
            before = set(rec.passed)
            print(f'estop: robot sat down in cell {rec.cell()}, passed '
                  f'{sorted(before)}')
            rec.freeze(True)
            rec.spin(REACTION_S)
            rec.call(rec.stop_client, 'rr stop')
            rec.wait_state(MissionState.STATE_PAUSED)
            self.assertTrue(rec.locked)
            rec.spin(FROZEN_S - REACTION_S)
            rec.freeze(False)
            rec.spin(2.0)
            rec.resume()
            t_end = rec.run_until_paused(RUN_LIMIT_S)
            rec.spin(2.0)
        finally:
            rec.close()
        self.assertTrue(before <= rec.passed, 'cells passed were forgotten')
        check_run(self, rec, spec, t_end, 'estop')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
