"""Gyro heading integration (spec section 6)."""

import math

import pytest

from lite3_launch_seq.core.heading import GyroHeading


def test_unknown_until_first_sample():
    """Yaw is None after reset until a sample arrives."""
    h = GyroHeading(0.0, 0.2)
    assert h.yaw is None
    h.add(10.0, 0.5)
    assert h.yaw == 0.0


def test_constant_rate_integrates():
    """0.3 rad/s for 2 s at 26 Hz gives 0.6 rad."""
    h = GyroHeading(0.0, 0.2)
    n = 52
    for i in range(n + 1):
        h.add(i * 2.0 / n, 0.3)
    assert h.yaw == pytest.approx(0.6, abs=1e-6)


def test_bias_removed_and_reset():
    """The fixed bias is subtracted; reset starts again from zero."""
    h = GyroHeading(0.01, 0.2)
    for i in range(101):
        h.add(i * 0.1, 0.01)
    assert h.yaw == pytest.approx(0.0, abs=1e-9)
    h.reset()
    assert h.yaw is None


def test_gap_not_integrated():
    """A gap longer than max_dt is counted, not integrated."""
    h = GyroHeading(0.0, 0.2)
    h.add(0.0, 1.0)
    h.add(1.0, 1.0)
    assert h.yaw == 0.0 and h.gaps == 1
    h.add(1.1, 1.0)
    assert h.yaw == pytest.approx(0.1)
    assert math.isfinite(h.yaw)
