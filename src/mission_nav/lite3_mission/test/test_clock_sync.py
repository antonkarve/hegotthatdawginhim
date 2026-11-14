"""Tests for core.clock_sync (P1 gate G6)."""

import random

from lite3_mission.core.clock_sync import OffsetEstimator
import pytest

TRUE_OFFSET = 1794393761.66


def test_minimum_delay_gives_offset():
    """With random positive delay, the estimate is offset + smallest delay."""
    rng = random.Random(1)
    est = OffsetEstimator(window_s=5.0, reset_s=1.0)
    delays = []
    for i in range(130):
        stamp = 3000.0 + i / 26.0
        delay = rng.uniform(0.002, 0.05)
        delays.append(delay)
        est.update(stamp + TRUE_OFFSET + delay, stamp)
    assert est.offset == pytest.approx(TRUE_OFFSET + min(delays), abs=1e-6)


def test_correct_maps_stamp_to_local_clock():
    """Corrected stamp is close to the true local time."""
    est = OffsetEstimator(window_s=5.0, reset_s=1.0)
    est.update(3000.0 + TRUE_OFFSET + 0.01, 3000.0)
    assert est.correct(3001.0) == pytest.approx(3001.0 + TRUE_OFFSET, abs=0.02)


def test_window_forgets_old_minimum():
    """A low sample older than the window no longer counts."""
    est = OffsetEstimator(window_s=1.0, reset_s=1.0)
    est.update(100.0, 100.0 - 0.10)        # sample 0.10
    est.update(100.5, 100.5 - 0.30)        # sample 0.30
    assert est.offset == pytest.approx(0.10)
    est.update(101.6, 101.6 - 0.30)        # first sample now outside window
    assert est.offset == pytest.approx(0.30)


def test_jump_resets_immediately():
    """A clock jump larger than reset_s is adopted at once."""
    est = OffsetEstimator(window_s=5.0, reset_s=1.0)
    est.update(100.0, 50.0)                 # offset 50
    assert est.update(100.1, 0.1) == pytest.approx(100.0)


def test_no_sample_raises():
    """correct() before any sample is an error."""
    with pytest.raises(RuntimeError):
        OffsetEstimator(window_s=5.0, reset_s=1.0).correct(1.0)


def test_rejects_bad_parameters():
    """Window and reset thresholds must be positive."""
    with pytest.raises(ValueError):
        OffsetEstimator(window_s=0.0, reset_s=1.0)
