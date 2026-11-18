"""Tests for core.tilt_fallback (odometry bridge after IMU gaps)."""

from lite3_mission.core.tilt_fallback import LEVEL, TiltFallback
import pytest

TILT = (0.1, -0.2)


def test_match_passes_through():
    fb = TiltFallback(0.5)
    assert fb.decide(3000.0, TILT) == TILT


def test_short_miss_is_skipped():
    """The first sample after a stall, ahead of its IMU sample, is skipped."""
    fb = TiltFallback(0.5)
    fb.decide(3000.0, TILT)
    assert fb.decide(3001.25, None) is None
    assert fb.decide(3001.255, TILT) == TILT


def test_long_miss_falls_back_to_level():
    fb = TiltFallback(0.5)
    fb.decide(3000.0, TILT)
    stamps = [3000.1 + 0.006 * i for i in range(100)]      # 0.6 s of misses
    results = [fb.decide(s, None) for s in stamps]
    for s, r in zip(stamps, results):
        assert r == (LEVEL if s - stamps[0] > 0.5 else None)
    assert results[-1] == LEVEL


def test_match_restarts_the_run():
    fb = TiltFallback(0.5)
    fb.decide(3000.0, None)
    fb.decide(3000.4, TILT)
    assert fb.decide(3000.8, None) is None     # new run starts at 3000.8


def test_backwards_clock_jump_restarts_the_run():
    fb = TiltFallback(0.5)
    fb.decide(3000.0, None)
    assert fb.decide(100.0, None) is None      # robot reboot
    assert fb.decide(100.6, None) == LEVEL


def test_zero_fallback_never_skips_twice():
    fb = TiltFallback(0.0)
    assert fb.decide(3000.0, None) is None
    assert fb.decide(3000.006, None) == LEVEL


def test_negative_fallback_rejected():
    with pytest.raises(ValueError):
        TiltFallback(-0.1)
