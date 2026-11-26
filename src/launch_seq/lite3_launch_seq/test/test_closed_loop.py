"""
P2-A1..A3: closed loop through mission_nav's gate and mux, simulated robot.

See closed_loop_common.py for the chain. Needs twist_mux and
lite3_locomotion. Run with ROS_LOCALHOST_ONLY=1 and a ROS_DOMAIN_ID no live
system uses.
"""

import os
import sys
import time
import unittest

import launch_testing
import launch_testing.asserts
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from closed_loop_common import chain, L, Probe, S  # noqa: E402


@pytest.mark.rostest
def generate_test_description():
    """Launch the chain with the shipped config."""
    return chain()


class TestClosedLoop(Probe, unittest.TestCase):
    """Scenarios run one after another, each from a fresh entry."""

    def test_a1_aligns_from_each_side(self):
        """P2-A1: ALIGNED within 15 s from -30, +8 and +30 deg."""
        for bearing in (-30.0, 8.0, 30.0):
            t0 = self._start(bearing_deg=bearing, ball_radius=20.0)
            done = self._spin(20.0, lambda: self._latest() in (L.STATUS_ALIGNED,
                                                               L.STATUS_FAILED))
            self.assertTrue(done, f'bearing {bearing}: no result in 20 s')
            t_end = next(t for t, m in self.status
                         if m.status in (L.STATUS_ALIGNED, L.STATUS_FAILED))
            self.assertEqual(self._latest(), L.STATUS_ALIGNED,
                             f'bearing {bearing}: '
                             f'{self.status[-1][1].reason}')
            self.assertLessEqual(t_end - t0, 15.0, f'bearing {bearing}')
            self._spin(1.0)     # let the robot settle after the zero burst
            self.assertLessEqual(abs(self._ball_x(bearing) - 320.0), 12.0,
                                 f'bearing {bearing}: ball not centred')
            self.assertLessEqual(abs(self.yaw[0]), 60.0)
            for _, m in self.robot:
                self.assertEqual((m.linear.x, m.linear.y, m.linear.z,
                                  m.angular.x, m.angular.y), (0.0,) * 5)
                self.assertLessEqual(abs(m.angular.z), 0.3 + 1e-6)
            self.assertTrue(any(abs(m.angular.z) > 0.0 for _, m in
                                self.robot) or abs(bearing) < 2,
                            'the robot never turned')

    def test_a2_hidden_ball_fails_still(self):
        """P2-A2: no ball: SEARCHING, no motion, FAILED at 30 s."""
        t0 = self._start(bearing_deg=0.0, hide_ball=True)
        done = self._spin(34.0, lambda: self._latest() == L.STATUS_FAILED)
        self.assertTrue(done, 'not FAILED within 34 s')
        t_fail = next(t for t, m in self.status
                      if m.status == L.STATUS_FAILED)
        self.assertGreaterEqual(t_fail - t0, 29.0)
        self.assertLessEqual(t_fail - t0, 31.5)
        seen = {m.status for _, m in self.status}
        self.assertNotIn(L.STATUS_ALIGNING, seen)
        self.assertTrue(all(abs(m.angular.z) < 1e-9 for _, m in self.robot),
                        'the robot moved with no ball')
        self.assertLess(abs(self.yaw[0]), 0.5)

    def test_a3_leaving_stops_the_robot(self):
        """P2-A3: leaving LAUNCH_ALIGN mid-turn stops the robot in 0.5 s."""
        self._start(bearing_deg=-30.0, ball_radius=20.0)
        turning = self._spin(5.0, lambda: any(abs(m.angular.z) > 0.05
                                              for _, m in self.robot))
        self.assertTrue(turning, 'never started turning')
        self._state(S.STATE_PAUSED)
        t_leave = time.monotonic()
        self._spin(2.0)
        late = [t for t, m in self.robot
                if t > t_leave + 0.5 and abs(m.angular.z) > 1e-9]
        self.assertEqual(late, [], 'robot still commanded 0.5 s after '
                                   'leaving LAUNCH_ALIGN')
        idle = [t for t, m in self.status
                if t > t_leave and m.status == L.STATUS_IDLE]
        self.assertTrue(idle and idle[0] - t_leave <= 0.5,
                        'launch_seq not IDLE within 0.5 s')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Everything exits cleanly."""

    def test_exit_codes(self, proc_info):
        """All processes exit with 0 or a signal."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
