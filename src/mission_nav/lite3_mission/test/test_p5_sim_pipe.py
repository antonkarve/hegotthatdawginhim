"""
P5 G5: the rotating-pipe cell crossed in simulation.

Arena arenas.arena_pipe: a corridor, the pipe obstacle in cell (1, 0)
(world3d.PIPE_FLOORS, dimensions UNVERIFIED), 3D sensing with the height
slice. A stand-in for perception publishes the terrain hint for (1, 0).

Checked: the cell is crossed once by the terrain behaviour (ON_TERRAIN), in
the high-step gait requested in the cell before and with the ordinary gait
back in the cell after; no step over the pipe breaks a rule of the crossing
(/sim/pipe_faults: gait, square, centred, no turning, no sidestep); no
collision; the run ends stopped in the final cell (3, 0).

The pipe left the course on 2026-11-25. This test keeps the scripted
crossing working, which is switched off by default since 2026-11-26
(terrain cells are driven through); it runs with terrain_scripted.
"""

import unittest

import arenas
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import Hint, MissionState
from lite3_mission_nav_common import contract_qos
import pytest
from sim_helpers import cell_of, sim_description, SimRecord
from transfer_interfaces.msg import MotionSimpleCMD

ARENA = 'arena_pipe'
PIPE, BEFORE, AFTER, FINAL = (1, 0), (0, 0), (2, 0), (3, 0)
# REG_LOW names the run's default gait: RUG general obstacle since 2026-11-27.
REG_LOW, HIGH_STEP = 0x21010401, 0x21010407
HEARTBEAT = 0x21040001
LIMIT_S = 360.0


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot (3D, pipe) and mission_nav with the slice."""
    # The pipe is stepped over by the scripted crossing (plan P5-D3, D4);
    # terrain cells are otherwise driven through since 2026-11-26.
    return sim_description(ARENA, final_cell=FINAL, slice_on=True,
                           robot_env={'FAKE_ROBOT_3D': 'pipe'},
                           terrain_scripted=True)


class TestPipeCrossing(unittest.TestCase):
    """Explore, step over the pipe, stop in the final cell."""

    def test_run(self, proc_info):
        """The pipe cell is crossed by the rules."""
        spec = arenas.arena_pipe()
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
            h.hint_id, h.kind, h.confidence = 3, Hint.KIND_UNEVEN_TERRAIN, 0.9
            h.near_cell_x, h.near_cell_y = PIPE
            h.far_cell_x, h.far_cell_y = PIPE
            h.position.x = PIPE[0] * spec.pitch
            hints.publish(h)

        rec.node.create_timer(2.0, send_hint)
        try:
            t0 = rec.start()
            t_end = rec.run_until_paused(LIMIT_S)
            rec.spin(2.0)
        finally:
            rec.close()
        states = [s for _, s in rec.states]
        summary = (f'passed {sorted(rec.passed)}, collisions '
                   f'{rec.collisions}, leg contact steps '
                   f'{rec.leg_contacts}, pipe faults {rec.pipe_faults}, '
                   f'states {states}, codes '
                   f'{[(hex(c), cell) for c, cell in codes]}')
        print(f'{ARENA}: {summary}')
        self.assertIsNotNone(t_end, f'not finished in {LIMIT_S} s; '
                             + summary)
        print(f'{ARENA}: run took {t_end - t0:.0f} s')
        self.assertTrue(rec.finished_in_final, summary)
        self.assertEqual(cell_of(*rec.poses[-1]), FINAL, summary)
        self.assertEqual(states.count(MissionState.STATE_ON_TERRAIN), 1,
                         summary)
        self.assertEqual(rec.pipe_faults, 0, summary)
        self.assertEqual(rec.collisions, 0, summary)
        visited = {cell_of(x, y) for x, y in rec.poses}
        self.assertEqual(visited - set(spec.cells), set(),
                         'robot left the layout')
        self.assertEqual(set(spec.cells) - rec.passed, set(), summary)
        # The ordinary gait at the start; high step asked for in the cell
        # before the pipe and the ordinary gait again in the cell after.
        self.assertEqual(codes, [(REG_LOW, BEFORE), (HIGH_STEP, BEFORE),
                                 (REG_LOW, AFTER)], summary)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
