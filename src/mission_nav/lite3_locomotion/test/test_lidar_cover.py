"""Tests for core/lidar_cover.py (plan P5 task 6, decisions P5-D9, D10)."""

import math

from lite3_locomotion.core.lidar_cover import (
    ABORTED, AheadTracker, CoverDetector, DONE, front_share, nearest_ahead,
    REQ_PAUSE_SLAM, REQ_RESUME_SLAM, scan_share, SHAKE, ShakeOff,
    ShakeParams, STILL_COVERED)
import pytest

INC = math.radians(0.5)
N = 720
SP = ShakeParams(arc_rad=0.8, turn_rps=0.4, turn_tol_rad=0.05,
                 timeout_s=30.0, request_timeout_s=5.0)


def _scan(front, sides=math.inf, back=math.inf):
    out = []
    for i in range(N):
        a = abs(math.degrees(-math.pi + i * INC))
        out.append(front if a <= 45 else sides if a <= 135 else back)
    return out


def _share(ranges):
    return front_share(ranges, -math.pi, INC, math.radians(45), 0.45, 12.0)


def test_front_share_counts_returns_ahead_only():
    assert _share(_scan(1.0)) == pytest.approx(1.0)
    assert _share(_scan(math.inf, sides=1.0, back=1.0)) == 0.0
    # Nearer than the slice's minimum range or past its maximum: no return.
    assert _share(_scan(0.2)) == 0.0
    assert _share(_scan(20.0)) == 0.0
    half = [1.0 if i % 2 else math.inf for i in range(N)]
    assert _share(half) == pytest.approx(0.5, abs=0.01)
    assert front_share([], 0.0, INC, 0.5, 0.45, 12.0) is None


def test_detector_needs_the_low_share_to_last():
    d = CoverDetector(cover_share=0.2, clear_share=0.6, hold_s=1.0)
    assert not d.update(0.0, 0.9)
    assert not d.update(0.1, 0.05)
    assert not d.update(0.9, 0.05)
    assert d.update(1.2, 0.05)
    # One scan through a gap does not clear it; a lasting view does.
    assert d.update(1.3, 0.7)
    assert d.update(1.4, 0.05)
    assert d.update(1.5, 0.7)
    assert d.update(2.4, 0.7)
    assert not d.update(2.6, 0.7)


def test_detector_ignores_one_low_scan_and_the_band_between():
    d = CoverDetector(cover_share=0.2, clear_share=0.6, hold_s=1.0)
    for k in range(50):
        # The lowest share of the 2026-11-24 runs was 0.22, once.
        share = 0.1 if k == 20 else 0.22 if k == 30 else 0.85
        assert not d.update(k * 0.1, share)
    d.covered = True
    for k in range(50):
        assert d.update(k * 0.1, 0.4)         # between the two thresholds
    assert d.update(6.0, None)                # no scan: no change


def _run(shake, covered_until_turned=None, refuse=None, silent=()):
    """Turn as told; the cover comes off after a total turn, if given."""
    t, yaw, turned, dt = 0.0, 0.3, 0.0, 0.1
    replies, requests, yaws = {}, [], []
    for _ in range(1000):
        covered = covered_until_turned is None or \
            turned < covered_until_turned
        out = shake.step(t, yaw, covered, replies)
        replies = {}
        for name in out.requests:
            requests.append(name)
            if name not in silent:
                replies[name] = (name != refuse, 'no')
        if out.finished:
            return out, requests, yaws, t
        yaw += out.wz * dt
        turned += abs(out.wz) * dt
        yaws.append(yaw)
        t += dt
    raise AssertionError('shake did not finish')


def test_shake_pauses_slam_turns_in_arcs_and_resumes_when_clear():
    out, requests, yaws, _ = _run(ShakeOff(SP, 0.3, 0.0),
                                  covered_until_turned=2.0)
    assert out.success
    assert requests == [REQ_PAUSE_SLAM, REQ_RESUME_SLAM]
    # Both ways, never past the arc.
    assert max(yaws) > 0.3 + 0.7 and min(yaws) < 0.3
    assert max(abs(y - 0.3) for y in yaws) <= SP.arc_rad + 0.05


def test_shake_gives_up_and_leaves_slam_paused():
    out, requests, yaws, t = _run(ShakeOff(SP, 0.3, 0.0))
    assert not out.success and out.error == STILL_COVERED
    assert requests == [REQ_PAUSE_SLAM]
    assert t == pytest.approx(SP.timeout_s, abs=0.3)
    assert min(yaws) < 0.3 - 0.7 and max(yaws) > 0.3 + 0.7


def test_shake_does_not_turn_before_slam_is_paused():
    shake = ShakeOff(SP, 0.0, 0.0)
    out = shake.step(0.0, 0.0, True)
    assert out.requests == [REQ_PAUSE_SLAM] and out.wz == 0.0
    out = shake.step(0.1, 0.0, True)
    assert out.requests == [] and out.wz == 0.0
    out = shake.step(0.2, 0.0, True, {REQ_PAUSE_SLAM: (True, '')})
    assert out.stage == SHAKE
    assert shake.step(0.3, 0.0, True).wz > 0.0


def test_shake_aborts_on_a_refused_or_unanswered_request():
    out, _, yaws, _ = _run(ShakeOff(SP, 0.3, 0.0), refuse=REQ_PAUSE_SLAM)
    assert out.stage == ABORTED and 'refused' in out.error and not yaws[1:]
    out, _, _, _ = _run(ShakeOff(SP, 0.3, 0.0), silent=(REQ_PAUSE_SLAM,))
    assert out.error == f'{REQ_PAUSE_SLAM}: no reply'
    out, _, _, _ = _run(ShakeOff(SP, 0.3, 0.0), covered_until_turned=1.0,
                        silent=(REQ_RESUME_SLAM,))
    assert out.error == f'{REQ_RESUME_SLAM}: no reply'
    assert DONE != out.stage


def _all(ranges):
    return scan_share(ranges, 0.45, 12.0)


def test_wall_right_ahead_is_not_a_cover():
    """Run9, 2026-11-26: nose to a wall, the sides still have returns."""
    d = CoverDetector(cover_share=0.2, clear_share=0.6, hold_s=1.0,
                      cover_all_share=0.08)
    wall = _scan(0.2, sides=0.6)        # ahead inside the minimum range
    assert _share(wall) == 0.0
    assert _all(wall) == pytest.approx(0.5, abs=0.01)
    for k in range(40):
        assert not d.update(k * 0.1, _share(wall), _all(wall))
    # Run9's numbers: no beam ahead, 0.17 to 0.22 of all beams.
    for k in range(40, 80):
        assert not d.update(k * 0.1, 0.0, 0.17)


def test_cover_needs_the_whole_scan_nearly_empty():
    d = CoverDetector(cover_share=0.2, clear_share=0.6, hold_s=1.0,
                      cover_all_share=0.08)
    draped = _scan(0.1, sides=0.1, back=0.1)
    assert _all(draped) == 0.0
    assert not d.update(0.0, _share(draped), _all(draped))
    assert d.update(1.1, _share(draped), _all(draped))
    # Clearing goes by the beams ahead, as before.
    seen = _scan(1.0, sides=1.0)
    assert d.update(1.2, _share(seen), _all(seen))
    assert not d.update(2.3, _share(seen), _all(seen))
    assert scan_share([], 0.45, 12.0) is None


def _box(wall_x=None, side_y=None):
    """Scan from the origin facing +x: a wall across x, walls along y."""
    out = []
    for i in range(N):
        a = -math.pi + i * INC
        r = math.inf
        if wall_x is not None and math.cos(a) > 1e-6:
            r = min(r, wall_x / math.cos(a))
        if side_y is not None and abs(math.sin(a)) > 1e-6:
            r = min(r, side_y / abs(math.sin(a)))
        out.append(r)
    return out


def _lane(ranges):
    return nearest_ahead(ranges, -math.pi, INC, 0.20, 0.45, 12.0)


def test_nearest_ahead_is_the_wall_across_the_lane():
    assert _lane(_box(wall_x=1.5)) == pytest.approx(1.5, abs=0.01)
    assert _lane(_box(wall_x=0.94, side_y=0.51)) == pytest.approx(
        0.94, abs=0.01)
    assert nearest_ahead([], 0.0, INC, 0.20, 0.45, 12.0) is None


def test_nearest_ahead_ignores_a_corridor_s_side_walls():
    # Curtain simulation, 2026-11-26: a corridor 1.02 m wide, open ahead.
    assert _lane(_box(side_y=0.51)) is None
    # The end wall of the corridor counts, the sides still do not.
    assert _lane(_box(wall_x=3.0, side_y=0.51)) == pytest.approx(
        3.0, abs=0.01)


def test_nearest_ahead_inside_the_minimum_range_is_no_return():
    assert _lane(_box(wall_x=0.3, side_y=0.51)) is None


def test_ahead_tracker_keeps_a_wall_that_came_inside_the_minimum_range():
    t = AheadTracker(range_min=0.45, near_m=0.55)
    for r in (0.94, 0.81, 0.69, 0.59, 0.46):       # run9, closing in
        assert t.update(r) == r
    for _ in range(20):
        assert t.update(None) == 0.45
    assert t.update(0.8) == 0.8                     # seen again


def test_ahead_tracker_open_space_is_unknown():
    t = AheadTracker(range_min=0.45, near_m=0.55)
    assert t.update(None) is None
    assert t.update(3.0) == 3.0
    # Returns lost from far away: not a wall (a covered lidar, open floor).
    assert t.update(None) is None
    assert t.update(None) is None


def test_ahead_tracker_lets_go_once_the_robot_has_gone_through():
    """A curtain closes in like a wall, then the robot walks through it."""
    t = AheadTracker(range_min=0.45, near_m=0.55)
    assert t.update(0.46, (1.0, 0.0)) == 0.46
    assert t.update(None, (1.2, 0.0)) == 0.45       # still short of it
    assert t.update(None, (1.45, 0.0)) == 0.45
    assert t.update(None, (1.5, 0.0)) is None       # past where it was
    assert t.update(None, (1.2, 0.0)) is None       # and forgotten
    # A wall: the robot cannot get that far, whatever the heading.
    assert t.update(0.46, (1.0, 0.0)) == 0.46
    for k in range(20):
        assert t.update(None, (1.15, 0.01 * k)) == 0.45
