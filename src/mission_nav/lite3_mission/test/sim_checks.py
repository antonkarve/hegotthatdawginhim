"""Assertions shared by the P3 simulation tests (not collected by pytest)."""

import math

import arenas
from lite3_mission.core.cells import CellParams, side_cells
from lite3_mission.core.grid import GridThresholds
from sim_helpers import (
    FIRST_GOAL_LIMIT_S, LIMITS, PITCH, RUN_LIMIT_S, SimRecord, cell_of)

# Must match config/mission_nav.yaml (exploration).
CP = CellParams(pitch=PITCH, inner_margin_m=0.1, min_free_frac=0.25,
                reach_m=0.25, max_attempts=2)
CLEARANCE_M = 0.35
FACING_TOL_RAD = 0.35           # mission control's face_tolerance_rad is 0.3


def opening_heading(spec, final_cell):
    """Return the arena heading from the final cell out of its opening."""
    a, b = side_cells(spec.opening)
    if final_cell not in (a, b):
        return None                 # a lab layout with the final cell set
    out = b if final_cell == a else a
    return math.atan2(out[1] - final_cell[1], out[0] - final_cell[0])


def run_and_check(test, arena_name: str, check_first_goal: bool,
                  required=None, final_cell=None, keepout=(),
                  on_record=None, limit_s: float = RUN_LIMIT_S) -> SimRecord:
    """
    Start exploration, record the run and check G5/G6/G8.

    For a known lab layout, required (cells to pass) and final_cell replace
    the arena's own, and the robot must never enter a keepout cell.
    on_record(rec) is called before the start (extra subscriptions); limit_s
    replaces the run length for runs with injected faults.
    """
    spec = getattr(arenas, arena_name)()
    rec = SimRecord()
    if on_record is not None:
        on_record(rec)
    try:
        t0 = rec.start()
        t_end = rec.run_until_paused(limit_s)
        rec.spin(2.0)                      # last markers
    finally:
        rec.close()
    summary = (f'passed {sorted(rec.passed)}, collisions {rec.collisions}, '
               f'leg contact steps {rec.leg_contacts}, '
               f'final {rec.final_cell}, max cmd {rec.max_cmd}')
    print(f'{arena_name}: {summary}')
    # G6
    test.assertIsNotNone(t_end, f'not finished in {limit_s} s; {summary}')
    print(f'{arena_name}: exploration took {t_end - t0:.0f} s')
    if required is None:
        required = arenas.required_cells(spec, CP, CLEARANCE_M,
                                         GridThresholds())
    test.assertEqual(set(required) - rec.passed, set(), summary)
    test.assertEqual(rec.collisions, 0, summary)
    visited = {cell_of(x, y) for x, y in rec.poses}
    test.assertEqual(visited - set(spec.cells), set(), 'robot left the layout')
    test.assertEqual(visited & set(keepout), set(), 'robot entered a keepout')
    test.assertEqual(rec.final_cell, final_cell or spec.final_cell(), summary)
    facing = opening_heading(spec, final_cell or spec.final_cell())
    if rec.finished_in_final and facing is not None:
        # Stopped in the final cell facing its opening (owner, 2026-11-25).
        off = math.remainder(rec.yaw - facing, 2 * math.pi)
        print(f'{arena_name}: heading {rec.yaw:.2f} rad in the final cell, '
              f'opening at {facing:.2f} rad')
        test.assertLess(abs(off), FACING_TOL_RAD, summary)
    # Nav2 output within the locomotion limits
    for got, limit in zip(rec.max_cmd, LIMITS):
        test.assertLessEqual(got, limit + 1e-6, summary)
    if check_first_goal:
        # G5: the first goal after the start cell is reached in time
        later = [t for t, c in rec.passed_times if c != (0, 0)]
        test.assertTrue(later, summary)
        test.assertLessEqual(min(later) - t0, FIRST_GOAL_LIMIT_S, summary)
        # G8: map -> arena published once, yaw only
        test.assertEqual(len(rec.arena_tfs), 1)
        tf = rec.arena_tfs[0].transform
        test.assertAlmostEqual(tf.translation.z, 0.0)
        test.assertAlmostEqual(tf.rotation.x, 0.0)
        test.assertAlmostEqual(tf.rotation.y, 0.0)
    return rec
