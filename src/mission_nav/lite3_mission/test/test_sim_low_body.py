"""
A body lower than leg odometry reports (2026-11-24, run 2).

Leg odometry z holds one value per mode, so when the robot crouches or
sits, base_footprint lies below the floor and the floor shows up 0.20 to
0.25 m high. With the slice from 0.20 m it was mapped as a wall 0.9 m ahead
of the start, which left the next cell without a goal point. The slice now
starts at 0.35 m (slice.yaml).

Here the fake robot (3D cloud, real lidar mount, the height slice running)
starts with its body 0.22 m low and stands up before the start; after a
while it is stopped, lowered by 0.25 m, raised and started again. Checked:
the map holds no wall away from the real walls, at start-up, after the
pause and at the end. How far the robot gets, and whether it touches a
wall, is the business of the exploration tests, not of this one (with the
0.72 m footprint it gets nowhere at present, history 2026-11-24); the
record of both is printed.
"""

import unittest

import arenas
import launch_testing
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
import pytest
from sim_helpers import sim_description, SimRecord
from std_msgs.msg import Float32

ARENA = 'arena_c'
START_DROP_M, PAUSE_DROP_M = 0.22, 0.25
LOW_S = 10.0                    # time spent low, at start-up and when paused
RUN_S = 40.0                    # exploring before the stop and after it
WALL_TOLERANCE_M = 0.2          # SLAM walls lie up to 7.5 cm off (P3)


@pytest.mark.rostest
def generate_test_description():
    """Launch the fake robot (3D, low body) and mission_nav with the slice."""
    return sim_description(
        ARENA, slice_on=True,
        robot_env={'FAKE_ROBOT_3D': 'flat',
                   'FAKE_ROBOT_BODY_DROP': str(START_DROP_M)})


class TestLowBody(unittest.TestCase):
    """Low at start-up and while paused; no floor in the map."""

    def test_floor_is_never_mapped_as_a_wall(self, proc_info):
        """No wall away from the real walls at any stage."""
        truth = arenas.render(getattr(arenas, ARENA)())
        false = {}
        rec = SimRecord()
        try:
            drop = rec.node.create_publisher(Float32, '/sim/body_drop', 10)
            rec.wait_for(lambda: rec.arena_tfs and rec.map is not None,
                         60.0, 'arena frame and map')
            rec.spin(LOW_S)                # mapping with the body low
            false['start'] = rec.false_walls(truth, WALL_TOLERANCE_M)
            drop.publish(Float32(data=0.0))
            rec.spin(2.0)
            rec.start()
            rec.spin(RUN_S)
            rec.stop()
            rec.spin(2.0)                  # stopped before it lowers
            drop.publish(Float32(data=PAUSE_DROP_M))
            rec.spin(LOW_S)
            false['paused'] = rec.false_walls(truth, WALL_TOLERANCE_M)
            drop.publish(Float32(data=0.0))
            rec.spin(2.0)
            rec.start()
            rec.spin(RUN_S)
            false['end'] = rec.false_walls(truth, WALL_TOLERANCE_M)
        finally:
            print(f'{ARENA}: occupied map pixels over {WALL_TOLERANCE_M} m '
                  f'from a real wall: {false}; passed {sorted(rec.passed)}, '
                  f'collisions {rec.collisions} beginning at '
                  f'{rec.collision_poses}')
            rec.close()
        self.assertEqual(false, {'start': 0, 'paused': 0, 'end': 0})
        states = [s for _, s in rec.states]
        self.assertEqual(states.count(MissionState.STATE_EXPLORING), 2)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
