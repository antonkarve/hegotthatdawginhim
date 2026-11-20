"""Tests for pose_speed.py."""

from lite3_mission_nav_common.pose_speed import PoseSpeed
import pytest


def test_standstill_is_zero_whatever_twist():
    ps = PoseSpeed(0.5)
    out = [ps.update(i * 0.01, 1.0, 2.0) for i in range(100)]
    assert out[0] is None
    assert out[-1] == pytest.approx(0.0)


def test_walking_speed():
    ps = PoseSpeed(0.5)
    v = None
    for i in range(200):
        v = ps.update(i * 0.01, 0.1 * i * 0.01, 0.0)
    assert v == pytest.approx(0.1, rel=0.02)


def test_stop_detected_within_window():
    ps = PoseSpeed(0.5)
    for i in range(100):
        ps.update(i * 0.01, 0.1 * i * 0.01, 0.0)       # walking to x = 0.1
    v = None
    for i in range(100, 160):
        v = ps.update(i * 0.01, 0.1, 0.0)              # stopped
    assert v == pytest.approx(0.0, abs=1e-9)


def test_clock_jump_restarts():
    ps = PoseSpeed(0.5)
    for i in range(100):
        ps.update(100 + i * 0.01, 0.0, 0.0)
    assert ps.update(1.0, 5.0, 5.0) is None


def test_bad_window():
    with pytest.raises(ValueError):
        PoseSpeed(0.0)
