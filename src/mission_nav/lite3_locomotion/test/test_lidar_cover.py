"""Tests for core/lidar_cover.py (plan P5 task 6, decisions P5-D9, D10)."""

import math

from lite3_locomotion.core.lidar_cover import (
    ABORTED, CoverDetector, DONE, front_share, REQ_PAUSE_SLAM,
    REQ_RESUME_SLAM, SHAKE, ShakeOff, ShakeParams, STILL_COVERED)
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
