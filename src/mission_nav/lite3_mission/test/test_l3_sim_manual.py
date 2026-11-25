"""
Overnight plan L3: manual teleoperation mid-run, then go (arena_a).

After three cells, the operator takes over (rr manual-mode calls the
manual service: MANUAL, lock set, our output off) and drives the robot
with the remote (/sim/remote) through open sides to the farthest cell not
yet passed, avoiding prop cells; MANUAL lasts at least 20 s. Then rr go:
exploration resumes from where the remote left the robot, the cells driven
through count as passed, the map is kept, and the run completes: every
required cell passed, no collision, the final cell found.
"""

import math
import time
import unittest

import arenas
from contingency_sim import (
    centres, check_run, ContingencyRecord, remote_route)
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
import pytest
from sim_helpers import RUN_LIMIT_S, sim_description

ARENA = 'arena_a'
CELLS_BEFORE = 3
MANUAL_MIN_S = 20.0
DRIVE_LIMIT_S = 90.0


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot and mission_nav."""
    return sim_description(ARENA)


class TestManual(unittest.TestCase):
    """Manual takeover, remote drive, then go; exploration completes."""

    def test_manual_then_go(self, proc_info):
        """Exploration completes; cells driven through are counted."""
        spec = getattr(arenas, ARENA)()
        rec = ContingencyRecord()
        try:
            rec.start()
            rec.wait_for(
                lambda: len(rec.passed - {(0, 0)}) >= CELLS_BEFORE and
                rec.cell() not in spec.props,
                120.0, f'{CELLS_BEFORE} cells passed, not in a prop cell')
            rec.call(rec.manual_client, 'manual service (rr manual-mode)')
            rec.wait_state(MissionState.STATE_MANUAL, 5.0)
            t_manual = time.monotonic()
            self.assertTrue(rec.locked)
            here = rec.cell()
            route = remote_route(spec, here, spec.props, rec.passed)
            print(f'manual: from {here} (passed {sorted(rec.passed)}), '
                  f'remote drives {route}')
            # From where it stands to its cell centre, then centre to centre.
            points = centres(route)
            rec.drive(points)
            end = points[-1]
            rec.wait_for(lambda: math.hypot(rec.poses[-1][0] - end[0],
                                            rec.poses[-1][1] - end[1]) < 0.1,
                         DRIVE_LIMIT_S, 'remote drive')
            rec.spin(max(0.0, MANUAL_MIN_S - (time.monotonic() - t_manual)))
            rec.spin(3.0)               # exploration's pose timer and markers
            driven = set(route[1:])
            print(f'manual: passed after the drive {sorted(rec.passed)}')
            rec.resume()
            t_end = rec.run_until_paused(RUN_LIMIT_S)
            rec.spin(2.0)
        finally:
            rec.close()
        self.assertTrue(driven <= rec.passed, f'driven {driven}')
        check_run(self, rec, spec, t_end, 'manual')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
