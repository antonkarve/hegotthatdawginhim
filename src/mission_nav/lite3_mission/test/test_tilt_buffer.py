"""Tests for core.tilt_buffer (odometry bridge robustness)."""

from lite3_mission.core.tilt_buffer import TiltBuffer
import pytest

RATE_HZ = 26.0


def _fill(buf: TiltBuffer, start_s: float, seconds: float) -> None:
    for i in range(int(seconds * RATE_HZ)):
        t = start_s + i / RATE_HZ
        buf.add(t, roll=t, pitch=-t)   # tilt encodes its own stamp


def test_nearest_sample_returned():
    """Lookup returns the sample closest in time."""
    buf = TiltBuffer(horizon_s=1.0)
    _fill(buf, 3000.0, 0.5)
    roll, pitch = buf.tilt_at(3000.0 + 5.2 / RATE_HZ, max_gap_s=0.2)
    assert roll == pytest.approx(3000.0 + 5 / RATE_HZ)
    assert pitch == pytest.approx(-roll)


def test_empty_and_too_far_give_none():
    """No sample, or nearest sample beyond max_gap_s, gives None."""
    buf = TiltBuffer(horizon_s=1.0)
    assert buf.tilt_at(3000.0, max_gap_s=0.2) is None
    buf.add(3000.0, 0.1, 0.2)
    assert buf.tilt_at(3000.3, max_gap_s=0.2) is None
    assert buf.tilt_at(3000.1, max_gap_s=0.2) == (0.1, 0.2)


def test_horizon_bounds_size():
    """Only samples within the horizon of the newest are kept."""
    buf = TiltBuffer(horizon_s=1.0)
    _fill(buf, 3000.0, 60.0)
    assert len(buf) <= RATE_HZ * 1.0 + 2


def test_out_of_order_samples_are_sorted():
    """A late-arriving older sample is still found."""
    buf = TiltBuffer(horizon_s=1.0)
    buf.add(3000.2, 0.2, 0.0)
    buf.add(3000.0, 0.0, 0.0)
    buf.add(3000.1, 0.1, 0.0)
    assert buf.tilt_at(3000.09, max_gap_s=0.05) == (0.1, 0.0)


def test_dropout_then_recovery():
    """After an IMU gap the lookup fails, then works when samples resume."""
    buf = TiltBuffer(horizon_s=1.0)
    _fill(buf, 3000.0, 1.0)
    assert buf.tilt_at(3001.5, max_gap_s=0.2) is None
    _fill(buf, 3001.5, 0.5)
    assert buf.tilt_at(3001.6, max_gap_s=0.2) is not None


def test_backwards_clock_jump_clears_old_epoch():
    """After a robot reboot the old samples go and the buffer stays bounded."""
    buf = TiltBuffer(horizon_s=1.0)
    _fill(buf, 3000.0, 5.0)
    _fill(buf, 10.0, 60.0)
    assert len(buf) <= RATE_HZ * 1.0 + 2
    roll, _ = buf.tilt_at(69.5, max_gap_s=0.2)
    assert roll == pytest.approx(69.5, abs=1 / RATE_HZ)
    assert buf.tilt_at(3004.0, max_gap_s=0.2) is None


def test_bad_horizon_rejected():
    """Horizon must be positive."""
    with pytest.raises(ValueError):
        TiltBuffer(horizon_s=0.0)
