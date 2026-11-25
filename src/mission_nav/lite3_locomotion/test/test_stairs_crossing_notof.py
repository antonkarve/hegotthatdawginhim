"""Tests for the stairs crossing without the ToF (lidar slice and pitch only)."""

from dataclasses import replace

from lite3_locomotion.core.stairs import PitchExitDetector, StairsParams
from lite3_locomotion.core.stairs_crossing import (
    ABORTED, CLEAR, CLIMB, CONFIRM, CrossingMachine, CrossingParams, DONE,
    Inputs, LINEUP, REQ_NORMAL_GAIT, REQ_PAUSE_SLAM, REQ_RESUME_SLAM,
    REQ_STAIRS_GAIT, RETURN, SWITCH, TURN)
import numpy as np
import pytest

P = CrossingParams(stairs=StairsParams(), side=8, left_cols=(0, 1),
                   right_cols=(6, 7), climb_speed_mps=0.1, lineup_gain=2.0,
                   heading_gain=1.0, max_turn_rps=0.3, lineup_timeout_s=10.0,
                   lineup_settle_ticks=3, confirm_timeout_s=3.0,
                   request_timeout_s=5.0, data_timeout_s=1.0,
                   tof_enabled=False)
DT = 0.1
CLEAR_SCAN = np.full(10, 1.2)      # next riser a tread on: no wall
WALL_SCAN = np.full(10, 0.55)      # returns at the first riser: a wall
UP, DOWN = -0.3, 0.3               # pitch while climbing and descending


class Run:
    """Drive the machine tick by tick with no ToF input."""

    def __init__(self, params=P):
        self.t = 0.0
        self.m = CrossingMachine(params, 0.0)
        self.requests = []

    def tick(self, pitch=0.0, yaw=0.0, replies=None, scan=CLEAR_SCAN,
             scan_age=0.0, herr=0.0, off=0.0, along=0.0):
        self.t += DT
        out = self.m.step(Inputs(self.t, None, None, float('inf'), yaw,
                                 pitch, replies or {}, scan, scan_age, herr,
                                 off, along))
        self.requests += out.requests
        return out


def to_climb(r, pitch=0.0):
    """Line up, confirm and switch gait; return at the start of CLIMB."""
    for _ in range(P.lineup_settle_ticks + P.confirm_ticks + 1):
        r.tick(pitch=pitch)
        if r.m.stage == SWITCH:
            break
    assert r.m.stage == SWITCH
    assert set(r.requests) == {REQ_STAIRS_GAIT, REQ_PAUSE_SLAM}
    r.tick(pitch=pitch, replies={REQ_STAIRS_GAIT: (True, ''),
                                 REQ_PAUSE_SLAM: (True, '')})
    assert r.m.stage == CLIMB


def test_happy_path_up_platform_down():
    r = Run()
    to_climb(r)
    out = r.tick()
    assert out.vx == pytest.approx(P.climb_speed_mps)
    for _ in range(5):
        r.tick(pitch=UP)
    # Level on the platform is not the end of the stairs.
    for _ in range(3 * P.stairs.exit_level_frames):
        r.tick(pitch=0.0)
    assert r.m.stage == CLIMB
    for _ in range(5):
        r.tick(pitch=DOWN)
    for _ in range(P.stairs.exit_level_frames):
        r.tick(pitch=0.0)
    assert r.m.stage in (CLEAR, RETURN)
    for _ in range(20):
        r.tick()
        if REQ_NORMAL_GAIT in r.requests:
            break
    assert r.m.stage == RETURN
    out = r.tick(replies={REQ_NORMAL_GAIT: (True, ''),
                          REQ_RESUME_SLAM: (True, '')})
    assert r.m.stage == DONE and out.finished and out.success


def test_wall_aborts_before_gait():
    r = Run()
    for _ in range(10):
        out = r.tick(scan=WALL_SCAN)
        if out.finished:
            break
    assert r.m.stage == ABORTED
    assert out.error == 'wall ahead, not a step'
    assert not r.m.engaged and REQ_STAIRS_GAIT not in r.requests


def test_no_scan_aborts_after_confirm_timeout():
    r = Run()
    for _ in range(int((P.confirm_timeout_s + 2.0) / DT)):
        out = r.tick(scan=None)
        if out.finished:
            break
    assert r.m.stage == ABORTED
    assert out.error == 'no scan to confirm the step'
    assert not r.m.engaged


def test_stale_scan_does_not_confirm():
    r = Run()
    for _ in range(P.lineup_settle_ticks + P.confirm_ticks + 2):
        r.tick(scan_age=5.0)
    assert r.m.stage == CONFIRM


def test_turn_moves_onto_lineup_point():
    r = Run()
    out = r.tick(along=0.10)              # 0.10 m past the point
    assert r.m.stage == TURN
    assert out.vx < 0.0
    out = r.tick(along=-0.10)             # short of it
    assert out.vx > 0.0
    r.tick(along=0.0)
    assert r.m.stage in (LINEUP, CONFIRM)


def test_lineup_squares_on_heading():
    r = Run()
    out = r.tick(herr=0.05)               # within turn_tol, outside 0.03
    assert r.m.stage == LINEUP
    assert out.wz > 0.0                   # turns towards the direction
    for _ in range(P.lineup_settle_ticks):
        r.tick(herr=0.0)
    assert r.m.stage == CONFIRM


def test_lineup_timeout():
    r = Run(replace(P, lineup_timeout_s=1.0))
    out = r.tick(herr=0.05)
    for _ in range(30):
        out = r.tick(herr=0.05 if r.t < 0.5 else 0.08)
        if out.finished:
            break
    assert out.error == 'could not square up'


def test_pitch_offset_at_start_is_the_reference():
    r = Run()
    # The IMU reads 0.2 rad standing (the abort limit stays absolute).
    to_climb(r, pitch=0.2)
    for _ in range(10):
        r.tick(pitch=0.2)
    assert r.m.stage == CLIMB
    for p in [0.2 + UP] * 5 + [0.2 + DOWN] * 5 + \
            [0.2] * P.stairs.exit_level_frames:
        r.tick(pitch=p)
    assert r.m.stage in (CLEAR, RETURN)


def test_no_tof_data_is_not_an_abort():
    r = Run()
    to_climb(r)
    for _ in range(int(3.0 / DT)):
        out = r.tick()
    assert not out.finished and r.m.stage == CLIMB


def test_pitch_exit_detector_needs_up_then_down():
    st = StairsParams()
    d = PitchExitDetector(st, 0.0)
    assert d.phase == 'level'
    assert not any(d.update(0.0) for _ in range(10))
    d.update(UP)
    assert d.phase == 'up'
    assert not any(d.update(0.0) for _ in range(10))
    d.update(DOWN)
    assert d.phase == 'down'
    res = [d.update(0.0) for _ in range(st.exit_level_frames)]
    assert res[-1] and not any(res[:-1])


def test_pitch_exit_detector_either_sign():
    st = StairsParams()
    d = PitchExitDetector(st, 0.0)
    d.update(DOWN)                        # IMU sign convention not assumed
    d.update(UP)
    assert d.phase == 'down'
    assert [d.update(0.0) for _ in range(st.exit_level_frames)][-1]


# Descent limit: nothing looks ahead after the stairs without the ToF.

PL = replace(P, notof_descent_max_m=1.2)


def _to_descent(r):
    to_climb(r)
    for _ in range(5):
        r.tick(pitch=UP)
    for _ in range(10):
        r.tick(pitch=0.0)
    for _ in range(5):
        r.tick(pitch=DOWN)
    assert r.m.stage == CLIMB


def test_descent_limit_aborts_when_the_floor_never_reads_level():
    r = Run(PL)
    _to_descent(r)
    # Down the stairs, but the body sways past exit_max_pitch_rad for good.
    sway = 2 * P.stairs.exit_max_pitch_rad
    out = None
    for i in range(200):
        out = r.tick(pitch=sway if i % 2 else -sway)
        if out.finished:
            break
    assert r.m.stage == ABORTED
    assert out.error == 'no level floor after the descent'
    assert out.vx == 0.0 and out.wz == 0.0
    assert REQ_NORMAL_GAIT not in r.requests          # the AI state is kept
    # 1.2 m at 0.1 m/s is 120 ticks from the first tick tilted down
    # (5 of them before this loop).
    assert 110 <= i <= 120


def test_descent_limit_is_not_reached_on_a_normal_descent():
    r = Run(PL)
    _to_descent(r)
    for _ in range(80):                 # 8 s more of descent: 0.8 m
        r.tick(pitch=DOWN)
    assert r.m.stage == CLIMB
    for _ in range(P.stairs.exit_level_frames):
        r.tick(pitch=0.0)
    assert r.m.stage in (CLEAR, RETURN)


def test_descent_limit_counts_only_from_the_descent():
    r = Run(PL)
    to_climb(r)
    for _ in range(5):
        r.tick(pitch=UP)
    # A long platform: 20 s level, more than the limit, is not the descent.
    for _ in range(200):
        r.tick(pitch=0.0)
    assert r.m.stage == CLIMB


def test_no_descent_limit_by_default():
    r = Run()
    _to_descent(r)
    for _ in range(200):
        r.tick(pitch=DOWN)
    assert r.m.stage == CLIMB


def test_climb_holds_the_crossing_direction_not_the_squared_heading():
    # Squared up to 0.02 rad short of the crossing direction (inside the
    # 0.03 rad tolerance): the climb steers that last bit out.
    r = Run()
    for _ in range(P.lineup_settle_ticks + P.confirm_ticks + 1):
        r.tick(yaw=0.10, herr=0.02)
        if r.m.stage == SWITCH:
            break
    assert r.m.stage == SWITCH
    r.tick(yaw=0.10, herr=0.02, replies={REQ_STAIRS_GAIT: (True, ''),
                                         REQ_PAUSE_SLAM: (True, '')})
    assert r.m.stage == CLIMB
    out = r.tick(yaw=0.10, herr=0.02)
    assert out.vx == pytest.approx(P.climb_speed_mps)
    assert out.wz == pytest.approx(P.heading_gain * 0.02)
    # On the crossing direction (IMU yaw 0.12): no turn.
    out = r.tick(yaw=0.12, herr=0.0)
    assert out.wz == pytest.approx(0.0, abs=1e-9)


# Standing back for the wall check (the scan's blind zone).

PB = replace(P, notof_lineup_back_m=0.05)


def test_turn_stands_back_behind_the_lineup_point():
    r = Run(PB)
    out = r.tick(along=0.0)             # on the point: 5 cm too far forward
    assert r.m.stage == TURN
    assert out.vx < 0.0 and out.vy == 0.0 and out.wz == 0.0
    out = r.tick(along=-0.10)           # too far back: forward again
    assert r.m.stage == TURN and out.vx > 0.0
    r.tick(along=-0.05)
    assert r.m.stage == LINEUP


def test_stand_back_is_not_used_with_the_tof():
    r = Run(replace(PB, tof_enabled=True))
    r.tick(along=0.30)
    assert r.m.stage == LINEUP          # along-track is ignored with the ToF


def test_wall_on_the_cell_side_is_seen_across_the_lineup_tolerance():
    # The wall face lies 0.46-0.48 m from the line-up point (history
    # 2026-11-25) and the scan drops returns under 0.45 m. From 0.05 m back,
    # within the 0.03 m tolerance either way, it stays in view and under
    # the wall limit of 0.68 m.
    scan_min = P.stairs.scan_min_range_m
    limit = 0.68
    for wall in (0.46, 0.48):
        for err in (-P.align_tol_m, 0.0, P.align_tol_m):
            seen_at = wall + PB.notof_lineup_back_m - err
            assert scan_min < seen_at < limit
    # On the point itself the nearest case falls into the blind zone.
    assert 0.46 - P.align_tol_m < scan_min
