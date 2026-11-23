"""
A competition-shaped run in simulation (booklet v6.3).

Arena arenas.arena_v63: 3 x 5 cells plus the final cell outside the block,
stairs in (4, 1) on the only way to it, 3D sensing (world3d V63_FLOORS: the
fake robot stands on the steps, its lidar and ToF see them). Nothing about
the layout is configured: no final cell, no allowed cells, no keepout. A
stand-in for perception publishes the stairs hint for cell (4, 1).

Expected: the robot covers every cell before the stairs, lines up in
(4, 0), crosses once in the stairs gait (enter AI in the cell before, exit
AI in the cell after: rule F.6), finds the final cell by the arena shape,
drives into it and stops there with the lock set. No collision, never
outside the layout, within the 12 minute session.
"""

import time
import unittest

import arenas
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import Hint, MissionState
from lite3_mission_nav_common import contract_qos
import pytest
from sim_helpers import cell_of, sim_description, SimRecord
from transfer_interfaces.msg import MotionSimpleCMD

ARENA = 'arena_v63'
STAIRS = (4, 1)
BEFORE, AFTER, FINAL = (4, 0), (4, 2), (5, 2)
AI_ENTER, AI_BASIC, AI_EXIT = 0x21010528, 0x2101052A, 0x2101052B
HEARTBEAT = 0x21040001
SESSION_S = 720.0                   # booklet H: one 12 minute session


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot (3D, stairs) and mission_nav, nothing preset."""
    return sim_description(ARENA, competition=True, slice_on=True,
                           robot_env={'FAKE_ROBOT_3D': 'v63'})


class TestCompetitionRun(unittest.TestCase):
    """Explore, cross the stairs, stop in the final cell."""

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
                   f'{rec.collisions}, final {rec.final_cell}, states '
                   f'{states}, codes {[(hex(c), cell) for c, cell in codes]}')
        print(f'{ARENA}: {summary}')
        self.assertIsNotNone(t_end, f'not finished in {SESSION_S} s; '
                             + summary)
        print(f'{ARENA}: run took {t_end - t0:.0f} s')
        self.assertTrue(rec.finished_in_final, summary)
        self.assertEqual(cell_of(*rec.poses[-1]), FINAL, summary)
        self.assertEqual(rec.final_cell, FINAL, summary)
        self.assertEqual(states.count(MissionState.STATE_ON_STAIRS), 1,
                         summary)
        self.assertEqual(rec.collisions, 0, summary)
        visited = {cell_of(x, y) for x, y in rec.poses}
        self.assertEqual(visited - set(spec.cells), set(),
                         'robot left the layout')
        self.assertEqual(set(spec.cells) - {STAIRS} - rec.passed, set(),
                         summary)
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
