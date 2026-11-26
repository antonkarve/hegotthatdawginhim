"""
P2-A4: the yaw limit holds through the whole chain.

The limit is set to 20 deg (margin 5) for this test only, with the ball at
30 deg: the robot must turn towards it, stop turning outward at the margin,
never pass 20 deg, hold still, and report FAILED by the 30 s limit. (The
plan's ball at 55 deg is outside the camera's view, about +-32 deg, so it
would only repeat P2-A2; redefined with the owner, 2026-11-26.)
"""

import os
import sys
import unittest

import launch_testing
import launch_testing.asserts
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from closed_loop_common import chain, L, Probe  # noqa: E402

LIMIT_DEG = 20.0


@pytest.mark.rostest
def generate_test_description():
    """Launch the chain with a 20 deg yaw limit."""
    return chain({'max_yaw_deg': LIMIT_DEG})


class TestYawLimit(Probe, unittest.TestCase):
    """Ball beyond the limit: stop at the margin, never pass the limit."""

    def test_a4_stops_at_the_limit(self):
        """P2-A4: true yaw stays within 20 deg; still at the end; FAILED."""
        t0 = self._start(bearing_deg=-30.0, ball_radius=20.0)
        peak = [0.0]

        def done():
            peak[0] = max(peak[0], abs(self.yaw[0]))
            return self._latest() == L.STATUS_FAILED

        history = lambda: [(round(t - t0, 2), m.status, m.reason)  # noqa: E731
                           for t, m in self.status]
        self.assertTrue(self._spin(40.0, done),
                        f'not FAILED within 40 s: {history()[-6:]}')
        t_fail = next(t for t, m in self.status
                      if m.status == L.STATUS_FAILED)
        self.assertLessEqual(t_fail - t0, 31.5, history()[-6:])
        self.assertGreater(peak[0], LIMIT_DEG - 8.0, 'never turned to it')
        self.assertLessEqual(peak[0], LIMIT_DEG, 'passed the yaw limit')
        late = [m for t, m in self.robot if t > t_fail + 0.6]
        self.assertTrue(all(abs(m.angular.z) < 1e-9 for m in late),
                        'still turning after FAILED')
        reasons = {m.reason for _, m in self.status}
        self.assertIn('at yaw limit margin', reasons)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Everything exits cleanly."""

    def test_exit_codes(self, proc_info):
        """All processes exit with 0 or a signal."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
