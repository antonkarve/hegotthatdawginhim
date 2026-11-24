"""Assertions shared by the P3 simulation tests (not collected by pytest)."""

import arenas
from lite3_mission.core.cells import CellParams
from lite3_mission.core.grid import GridThresholds
from sim_helpers import (
    FIRST_GOAL_LIMIT_S, LIMITS, PITCH, RUN_LIMIT_S, SimRecord, cell_of)

# Must match config/mission_nav.yaml (exploration).
CP = CellParams(pitch=PITCH, inner_margin_m=0.1, min_free_frac=0.25,
                reach_m=0.25, max_attempts=2)
CLEARANCE_M = 0.35


def run_and_check(test, arena_name: str, check_first_goal: bool,
                  required=None, final_cell=None, keepout=()) -> None:
    """
    Start exploration, record the run and check G5/G6/G8.

    For a known lab layout, required (cells to pass) and final_cell replace
    the arena's own, and the robot must never enter a keepout cell.
    """
    spec = getattr(arenas, arena_name)()
    rec = SimRecord()
    try:
        t0 = rec.start()
        t_end = rec.run_until_paused(RUN_LIMIT_S)
        rec.spin(2.0)                      # last markers
    finally:
        rec.close()
    summary = (f'passed {sorted(rec.passed)}, collisions {rec.collisions}, '
               f'leg contact steps {rec.leg_contacts}, '
               f'final {rec.final_cell}, max cmd {rec.max_cmd}')
    print(f'{arena_name}: {summary}')
    # G6
    test.assertIsNotNone(t_end, f'not finished in {RUN_LIMIT_S} s; {summary}')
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
