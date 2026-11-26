"""P2 gate G1: clamping, watchdog, stop detection and ToF check (core/limits.py)."""

import math

import pytest

from lite3_locomotion.core.limits import (
    clamp, launch_yaw, Limits, no_reverse_at_start, StoppedDetector,
    tof_blocked, Watchdog, ZERO)

LIM = Limits(max_linear_mps=0.3, max_lateral_mps=0.15,
             max_angular_rps=0.5, terrain_max_speed_mps=0.15)
NAN, INF = float('nan'), float('inf')


def test_within_limits_unchanged():
    assert clamp((0.1, -0.05, 0.2), LIM, False) == (0.1, -0.05, 0.2)


@pytest.mark.parametrize('cmd,expected', [
    ((1.0, 0.0, 0.0), (0.3, 0.0, 0.0)),
    ((-1.0, 0.0, 0.0), (-0.3, 0.0, 0.0)),
    ((0.0, 0.5, 0.0), (0.0, 0.15, 0.0)),
    ((0.0, -0.5, 0.0), (0.0, -0.15, 0.0)),
    ((0.0, 0.0, 2.0), (0.0, 0.0, 0.5)),
    ((0.0, 0.0, -2.0), (0.0, 0.0, -0.5)),
])
def test_per_axis_limits(cmd, expected):
    assert clamp(cmd, LIM, False) == expected


@pytest.mark.parametrize('cmd', [
    (NAN, 0.0, 0.0), (0.0, INF, 0.0), (0.0, 0.0, -INF), (NAN, NAN, NAN)])
def test_non_finite_gives_zero(cmd):
    assert clamp(cmd, LIM, False) == ZERO


def test_terrain_caps_planar_speed_and_keeps_direction():
    vx, vy, wz = clamp((0.3, 0.15, 0.4), LIM, True)
    assert math.hypot(vx, vy) == pytest.approx(0.15)
    assert vy / vx == pytest.approx(0.15 / 0.3)
    assert wz == 0.4


def test_terrain_leaves_slow_command_unchanged():
    assert clamp((0.1, 0.0, 0.0), LIM, True) == (0.1, 0.0, 0.0)


def test_watchdog_never_fed_is_expired():
    assert Watchdog(0.3).expired(0.0)


def test_watchdog_boundary():
    w = Watchdog(0.3)
    w.feed(10.0)
    assert not w.expired(10.29)
    assert w.expired(10.31)
    w.feed(10.31)
    assert not w.expired(10.5)


def test_stopped_detector_needs_hold():
    d = StoppedDetector(0.03, 0.5, 10.0)
    d.update(0.0, 0.01)
    assert not d.stopped(0.4)
    d.update(0.5, 0.02)
    assert d.stopped(0.5)


def test_stopped_detector_resets_on_motion():
    d = StoppedDetector(0.03, 0.5, 10.0)
    d.update(0.0, 0.0)
    d.update(0.4, 0.1)
    d.update(0.6, 0.0)
    assert not d.stopped(1.0)
    assert d.stopped(1.1)


def test_stopped_detector_non_finite_counts_as_moving():
    d = StoppedDetector(0.03, 0.5, 10.0)
    d.update(0.0, 0.0)
    d.update(0.3, NAN)
    assert not d.stopped(1.0)


def test_stopped_detector_stale_odometry_is_not_stopped():
    """C4 fails safe: no fresh odometry means the robot may be moving."""
    d = StoppedDetector(0.03, 0.5, 0.5)
    assert not d.stopped(0.0)                  # no data yet
    d.update(0.0, 0.0)
    d.update(1.0, 0.0)
    assert d.stopped(1.0)
    assert d.stopped(1.5)
    assert not d.stopped(1.6)                  # last sample 0.6 s old
    d.update(1.7, 0.0)
    assert d.stopped(1.7)                      # below since 0.0, fresh again


def _grid(value):
    return [[value] * 8 for _ in range(8)]


def test_tof_clear():
    assert not tof_blocked(_grid(1.0), [6, 7], 0.15, 0.0, 0.2)


def test_tof_near_range_blocks():
    g = _grid(1.0)
    g[7][3] = 0.1
    assert tof_blocked(g, [6, 7], 0.15, 0.0, 0.2)


def test_tof_near_range_outside_rows_ignored():
    g = _grid(1.0)
    g[0][3] = 0.1
    assert not tof_blocked(g, [6, 7], 0.15, 0.0, 0.2)


def test_tof_invalid_zones_ignored():
    g = _grid(1.0)
    g[7][0], g[7][1], g[7][2] = NAN, 0.0, -1.0
    assert not tof_blocked(g, [6, 7], 0.15, 0.0, 0.2)


def test_tof_stale_or_missing_blocks():
    assert tof_blocked(_grid(1.0), [6, 7], 0.15, 0.3, 0.2)
    assert tof_blocked(None, [6, 7], 0.15, 0.0, 0.2)


@pytest.mark.parametrize('wz, expected', [
    (0.1, 0.1), (-0.2, -0.2), (0.8, 0.3), (-5.0, -0.3), (0.0, 0.0),
    (float('nan'), 0.0), (float('inf'), 0.0), (float('-inf'), 0.0)])
def test_launch_yaw_clamped_and_finite(wz, expected):
    assert launch_yaw(wz, 0.3) == pytest.approx(expected)


def test_no_reverse_in_the_start_cell():
    assert no_reverse_at_start(-0.05, (0, 0)) == 0.0
    assert no_reverse_at_start(-0.05, None) == 0.0          # pose not known
    assert no_reverse_at_start(0.2, (0, 0)) == 0.2
    assert no_reverse_at_start(0.0, (0, 0)) == 0.0
    assert no_reverse_at_start(-0.05, (1, 0)) == -0.05      # elsewhere
    assert no_reverse_at_start(-0.05, (2, -1), start_cell=(2, -1)) == 0.0
