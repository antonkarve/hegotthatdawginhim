"""
A competition-shaped run in simulation (booklet v6.3).

Arena arenas.arena_v63: 3 x 5 cells plus the final cell outside the block,
stairs in (4, 1) on the only way to it, 3D sensing (world3d V63_FLOORS: the
fake robot stands on the steps, its lidar and ToF see them). Nothing about
the layout is configured: no final cell, no allowed cells, no keepout. A
stand-in for perception publishes the stairs hint for cell (4, 1).

Checked: the robot covers every cell before the stairs, lines up in (4, 0),
crosses once in the stairs gait (enter AI in the cell before, exit AI in the
cell after: rule F.6) and stands in the cell after the stairs, (4, 2), within
0.15 m of its centre line. No collision, never outside the layout, within the 12
minute session.

Not reached yet, and not checked here (history 2026-11-23): the final cell.
When mapping resumes after the crossing, the position estimate shifts by
about 0.2 m (the first scan is matched against scans from the other side of
the stairs), which in a 1 m cell is enough for Nav2 to refuse to turn, so
the run ends PAUSED in (4, 2). The final-cell logic itself is covered by
test_walls.py, test_explore.py and test_mission_flow_v63.py.
"""

import time
import unittest

import arenas
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import Hint, MissionState
from lite3_mission_nav_common import contract_qos
import pytest
from sim_helpers import cell_of, PITCH, sim_description, SimRecord
from transfer_interfaces.msg import MotionSimpleCMD

ARENA = 'arena_v63'
STAIRS = (4, 1)
BEFORE, AFTER, FINAL = (4, 0), (4, 2), (5, 2)
AI_ENTER, AI_BASIC, AI_EXIT = 0x21010528, 0x2101052A, 0x2101052B
REG_LOW = 0x21010401      # the run's default gait: RUG general obstacle since 2026-11-27
HEARTBEAT = 0x21040001
SESSION_S = 720.0                   # booklet H: one 12 minute session


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot (3D, stairs) and mission_nav, nothing preset."""
    return sim_description(ARENA, competition=True, slice_on=True,
                           robot_env={'FAKE_ROBOT_3D': 'v63'})


class TestCompetitionRun(unittest.TestCase):
    """Explore, cross the stairs, stand in the cell after them."""

    def test_run(self, proc_info):
        """One whole run with nothing about the layout configured."""
        spec = arenas.arena_v63()
        rec = SimRecord()
        codes = []                  # (code, robot cell when it was sent)

        def on_code(msg):
            if msg.cmd_code != HEARTBEAT and rec.poses:
                codes.append((msg.cmd_code, cell_of(*rec.poses[-1])))

        rec.node.create_subscription(MotionSimpleCMD, '/sim/simple_cmd',
                                     on_code, 50)
        at_state = []               # (state, true pose) at each state change
        rec.node.create_subscription(
            MissionState, '/mission/state',
            lambda m: at_state.append(
                (m.state, tuple(round(v, 2) for v in rec.poses[-1])
                 if rec.poses else None)), contract_qos.MISSION_STATE)
        hints = rec.node.create_publisher(Hint, '/perception/hints',
                                          contract_qos.HINTS)

        def send_hint():
            h = Hint()
            h.header.frame_id = 'arena'
            h.header.stamp = rec.node.get_clock().now().to_msg()
            h.hint_id, h.kind, h.confidence = 1, Hint.KIND_STAIRS, 0.9
            h.near_cell_x, h.near_cell_y = STAIRS
            h.far_cell_x, h.far_cell_y = STAIRS
            hints.publish(h)

        rec.node.create_timer(2.0, send_hint)
        try:
            t0 = rec.start()
            t_end = rec.run_until_paused(SESSION_S)
            rec.spin(2.0)
        finally:
            rec.close()
        states = [s for _, s in rec.states]
        summary = (f'passed {sorted(rec.passed)}, collisions '
                   f'{rec.collisions} at {rec.collision_poses}, leg contact '
                   f'steps '
                   f'{rec.leg_contacts}, final {rec.final_cell}, states '
                   f'{states}, codes {[(hex(c), cell) for c, cell in codes]}')
        print(f'{ARENA}: {summary}')
        print(f'{ARENA}: true pose at each state change {at_state}, '
              f'at the end {tuple(round(v, 2) for v in rec.poses[-1])}')
        self.assertIsNotNone(t_end, f'not finished in {SESSION_S} s; '
                             + summary)
        print(f'{ARENA}: run took {t_end - t0:.0f} s')
        self.assertEqual(states.count(MissionState.STATE_ON_STAIRS), 1,
                         summary)
        self.assertEqual(rec.collisions, 0, summary)
        visited = {cell_of(x, y) for x, y in rec.poses}
        self.assertEqual(visited - set(spec.cells), set(),
                         'robot left the layout')
        # Every cell before the stairs, and the cell after them.
        self.assertEqual(set(spec.cells) - {STAIRS, FINAL} - rec.passed,
                         set(), summary)
        self.assertIn(cell_of(*rec.poses[-1]), (AFTER, FINAL), summary)
        # Near the crossing line when standing after the stairs: within
        # 0.15 m, about what the 1 m cell leaves for turning on the spot
        # (0.51 m to the wall, 0.345 m corner radius). Runs measured 0.07
        # to 0.10 m, which is the map's own error at the line-up point: the
        # behaviour centres on the line as the map shows it.
        after = [p for st, p in at_state
                 if st == MissionState.STATE_EXPLORING and p
                 and cell_of(*p) == AFTER]
        self.assertTrue(after, summary)
        self.assertLess(abs(after[0][0] - STAIRS[0] * PITCH), 0.15, summary)
        # The ordinary gait is requested at the start (plan P5-D7).
        self.assertEqual(codes[0], (REG_LOW, (0, 0)), summary)
        codes = codes[1:]
        # Rule F.6: AI from the cell before the stairs to the cell after.
        self.assertEqual([c for c, _ in codes[:3]],
                         [AI_ENTER, AI_BASIC, AI_EXIT], summary)
        self.assertEqual(codes[0][1], BEFORE, summary)
        self.assertEqual(codes[2][1], AFTER, summary)
        self.assertNotIn(AI_ENTER, [c for c, _ in codes[3:]], summary)
        time.sleep(0.5)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
