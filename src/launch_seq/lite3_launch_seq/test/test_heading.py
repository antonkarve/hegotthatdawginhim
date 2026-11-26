"""Heading since entry: gyro integration and IMU orientation."""

import math

import pytest

from lite3_launch_seq.core.heading import GyroHeading
from lite3_launch_seq.core.heading import OrientationHeading, quat_yaw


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


def _q(yaw_deg):
    """Quaternion (x, y, z, w) of a pure yaw."""
    h = math.radians(yaw_deg) / 2.0
    return 0.0, 0.0, math.sin(h), math.cos(h)


def test_quat_yaw_and_invalid():
    """Yaw from a quaternion; the all-zero quaternion is no orientation."""
    assert math.degrees(quat_yaw(*_q(30.0))) == pytest.approx(30.0)
    assert math.degrees(quat_yaw(*_q(-170.0))) == pytest.approx(-170.0)
    assert quat_yaw(0.0, 0.0, 0.0, 0.0) is None


def test_orientation_relative_to_entry():
    """Yaw counts from the first sample after reset, CCW positive."""
    h = OrientationHeading()
    assert h.yaw is None
    h.add(0.0, 0.0, 0.0, 0.0)               # ignored
    assert h.yaw is None
    h.add(*_q(-4.7))
    h.add(*_q(3.8))                          # the robot run of 2026-11-27
    assert math.degrees(h.yaw) == pytest.approx(8.5)
    h.reset()
    assert h.yaw is None
    h.add(*_q(100.0))
    assert h.yaw == 0.0


def test_orientation_unwraps_past_180():
    """A turn through +-180 deg stays continuous."""
    h = OrientationHeading()
    for d in range(150, 250, 5):             # 150 .. 245 deg, wraps at 180
        h.add(*_q(d))
    assert math.degrees(h.yaw) == pytest.approx(95.0)
    for d in range(245, -60, -5):            # back past the start
        h.add(*_q(d))
    assert math.degrees(h.yaw) == pytest.approx(-205.0)
