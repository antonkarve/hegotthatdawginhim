"""Tests for core/pose_jump.py."""

import math

from lite3_mission.core.pose_jump import JumpFilter
import pytest

DT = 0.005          # /leg_odom2 at about 200 Hz


def _walk(f, t, x, y, vx, n):
    out = None
    for _ in range(n):
        t += DT
        x += vx * DT
        out = f.update(t, x, y)
    return t, x, y, out


def test_walking_passes_unchanged():
    f = JumpFilter(2.0, 0.05)
    t, x, y, out = _walk(f, 0.0, 0.0, 0.0, 1.0, 400)       # 1 m/s, 2 s
    assert out == pytest.approx((x, y))
    assert f.jumps == 0


def test_first_ai_entry_reset_is_removed():
    # walk_cells__2026-11-20: (2.64, 0.53) to (-0.01, 0.00) in one sample.
    f = JumpFilter(2.0, 0.05)
    f.update(0.0, 2.64, 0.53)
    assert f.update(DT, -0.01, 0.00) == pytest.approx((2.64, 0.53))
    assert f.jumps == 1
    assert f.last_jump_m == pytest.approx(math.hypot(2.65, 0.53))
    # Motion after the jump is kept.
    assert f.update(2 * DT, 0.00, 0.00) == pytest.approx((2.65, 0.53))


def test_ai_enter_and_exit_keep_the_distance_walked():
    # AI walk 2026-11-21: 0.36 m at enter AI, and exit AI returns to the
    # pre-AI position whatever was walked in between.
    f = JumpFilter(2.0, 0.05)
    t, x, y, out = _walk(f, 0.0, 0.07, -0.13, 0.0, 10)
    t += DT
    f.update(t, 0.00, 0.22)                                # enter AI
    t, x, y, out = _walk(f, t, 0.00, 0.22, 0.5, 400)       # 1 m in AI
    assert out == pytest.approx((0.07 + 1.0, -0.13))
    t += DT
    out = f.update(t, 0.07, -0.13)                         # exit AI
    assert out == pytest.approx((1.07, -0.13))
    assert f.jumps == 2


def test_gap_in_the_data_is_not_a_jump():
    # 0.66 m over a 3.78 s stall in the recording (walk_cells, 131.5 s).
    f = JumpFilter(2.0, 0.05)
    f.update(0.0, 0.0, 0.0)
    assert f.update(3.78, 0.66, 0.0) == pytest.approx((0.66, 0.0))
    assert f.jumps == 0


def test_reboot_with_backwards_clock_is_removed():
    f = JumpFilter(2.0, 0.05)
    f.update(1000.0, 3.0, 1.0)
    assert f.update(5.0, 0.0, 0.0) == pytest.approx((3.0, 1.0))
    assert f.update(5.0 + DT, 0.004, 0.0) == pytest.approx((3.004, 1.0))


def test_bad_parameters():
    with pytest.raises(ValueError):
        JumpFilter(0.0, 0.05)
    with pytest.raises(ValueError):
        JumpFilter(2.0, -0.1)
