"""
P5 G6: a curtain pushed through, and the lidar covered by it.

Arena arenas.arena_curtain: a corridor with a curtain between (1, 0) and
(2, 0). The fake robot's scan sees the curtain as a wall; the robot walks
through it, and the curtain then lies over the lidar (no scan return)
until the robot has turned 1.5 rad in total. A stand-in for perception
publishes the curtain hint with a current stamp, as perception does while
the curtain is in view.

The cell behind the curtain, (2, 0), is taken as a terrain cell (owner,
2026-11-25): the push is walked in the high-step gait and ends in that
cell. Terrain cells are driven through like any other cell (owner,
2026-11-26): Nav2 drives the robot out of it, still in the high-step gait.

Checked: the curtain is pushed through once (PUSHING_CURTAIN) in the
high-step gait asked for in the cell before; the covered lidar is reported
and cleared by turning; the robot leaves the terrain cell without a
scripted crossing (no ON_TERRAIN) and has the ordinary gait back in the
cell after; the map
gains no wall away from the real walls and the curtain; no collision; the
run ends stopped in the final cell (3, 0).
"""

import unittest

import arenas
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import Hint, MissionState
from lite3_mission_nav_common import contract_qos
import pytest
from sim_helpers import cell_of, sim_description, SimRecord
from std_msgs.msg import Bool
from transfer_interfaces.msg import MotionSimpleCMD

ARENA = 'arena_curtain'
NEAR, FAR, FINAL = (1, 0), (2, 0), (3, 0)
LIMIT_S = 360.0
WALL_TOLERANCE_M = 0.2
# REG_LOW names the run's default gait: RUG general obstacle since 2026-11-27.
REG_LOW, HIGH_STEP = 0x21010401, 0x21010407
HEARTBEAT = 0x21040001


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot with a curtain that covers the lidar."""
    return sim_description(
        ARENA, final_cell=FINAL,
        robot_env={'FAKE_ROBOT_CURTAIN': '1 0 2 0',
                   'FAKE_ROBOT_CURTAIN_COVERS': '1',
                   'FAKE_ROBOT_COVER_OFF_TURN_RAD': '1.5'})


class TestCurtain(unittest.TestCase):
    """Explore, push through, shake the curtain off, finish."""

    def test_run(self, proc_info):
        """Curtain passed once; covered lidar cleared; final cell."""
        spec = arenas.arena_curtain()
        truth = arenas.render(spec)
        # The curtain is a wall to the lidar: part of the true map here.
        x = (NEAR[0] + FAR[0]) / 2.0 * spec.pitch
        for k in range(-10, 11):
            r, c = truth.to_pixel(x, k * 0.05)
            truth.data[r, c] = arenas.OCC
        rec = SimRecord()
        covered, reported = [], []
        codes = []                  # (code, robot cell when it was sent)

        def on_code(msg):
            if msg.cmd_code != HEARTBEAT and rec.poses:
                codes.append((msg.cmd_code, cell_of(*rec.poses[-1])))

        rec.node.create_subscription(MotionSimpleCMD, '/sim/simple_cmd',
                                     on_code, 50)
        rec.node.create_subscription(
            Bool, '/sim/lidar_covered', lambda m: covered.append(m.data), 10)
        rec.node.create_subscription(
            Bool, '/mission_nav/lidar_covered',
            lambda m: reported.append(m.data), contract_qos.LATCHED)
        hints = rec.node.create_publisher(Hint, '/perception/hints',
                                          contract_qos.HINTS)

        def send_hint():
            h = Hint()
            h.header.frame_id = 'arena'
            h.header.stamp = rec.node.get_clock().now().to_msg()
            h.hint_id, h.kind, h.confidence = 5, Hint.KIND_CURTAIN, 0.9
            h.near_cell_x, h.near_cell_y = NEAR
            h.far_cell_x, h.far_cell_y = FAR
            h.position.x = x
            hints.publish(h)

        rec.node.create_timer(0.3, send_hint)
        try:
            t0 = rec.start()
            t_end = rec.run_until_paused(LIMIT_S)
            rec.spin(2.0)
            false_walls = rec.false_walls(truth, WALL_TOLERANCE_M)
        finally:
            rec.close()
        states = [s for _, s in rec.states]
        summary = (f'passed {sorted(rec.passed)}, collisions '
                   f'{rec.collisions}, leg contact steps '
                   f'{rec.leg_contacts}, curtain passes '
                   f'{rec.curtain_passes}, lidar covered {True in covered}, '
                   f'reported {True in reported}, false wall pixels '
                   f'{false_walls}, states {states}, codes '
                   f'{[(hex(c), cell) for c, cell in codes]}')
        print(f'{ARENA}: {summary}')
        self.assertIsNotNone(t_end, f'not finished in {LIMIT_S} s; '
                             + summary)
        print(f'{ARENA}: run took {t_end - t0:.0f} s')
        self.assertTrue(rec.finished_in_final, summary)
        self.assertEqual(cell_of(*rec.poses[-1]), FINAL, summary)
        self.assertEqual(states.count(MissionState.STATE_PUSHING_CURTAIN), 1,
                         summary)
        self.assertEqual(rec.curtain_passes, 1, summary)
        # Terrain cells are driven through (owner, 2026-11-26): no scripted
        # crossing out of the cell behind the curtain. Until then this was
        # one ON_TERRAIN and a second high-step request in that cell.
        self.assertEqual(states.count(MissionState.STATE_ON_TERRAIN), 0,
                         summary)
        # Ordinary gait at the start; high step for the push, asked for in
        # the cell before the curtain and kept through the cell behind it;
        # the ordinary gait back in the cell after it.
        self.assertEqual(codes, [(REG_LOW, (0, 0)), (HIGH_STEP, NEAR),
                                 (REG_LOW, FINAL)],
                         summary)
        # Covered after the pass, seen by the node, clear again at the end.
        self.assertIn(True, covered, summary)
        self.assertIn(True, reported, summary)
        self.assertFalse(covered[-1], summary)
        self.assertFalse(reported[-1], summary)
        self.assertEqual(false_walls, 0, summary)
        self.assertEqual(rec.collisions, 0, summary)
        self.assertEqual(set(spec.cells) - rec.passed, set(), summary)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
