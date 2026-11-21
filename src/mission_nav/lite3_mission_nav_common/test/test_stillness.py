"""Tests for stillness.StoppedDetector (moved from lite3_mission, 2026-11-22)."""

from lite3_mission_nav_common.stillness import StoppedDetector
import pytest


def test_hold_restart_and_nan():
    det = StoppedDetector(0.02, 1.0, 10.0)
    det.update(0.0, 0.0)
    assert not det.stopped(0.0)
    det.update(0.9, 0.01)
    assert not det.stopped(0.9)
    det.update(1.0, 0.0)
    assert det.stopped(1.0)
    det.update(1.1, 0.05)                   # moved: restart
    assert not det.stopped(1.1)
    det.update(1.5, 0.0)
    assert not det.stopped(1.5)
    det.update(2.5, 0.0)
    assert det.stopped(2.5)
    det.update(2.6, float('nan'))
    assert not det.stopped(2.6)


def test_stale_measurement_is_not_stopped():
    det = StoppedDetector(0.02, 0.5, 0.5)
    assert not det.stopped(0.0)
    det.update(0.0, 0.0)
    det.update(1.0, 0.0)
    assert det.stopped(1.5)
    assert not det.stopped(1.6)


@pytest.mark.parametrize('args', [(0.0, 1.0, 1.0), (0.02, -1.0, 1.0),
                                  (0.02, 1.0, 0.0)])
def test_rejects_bad_params(args):
    with pytest.raises(ValueError):
        StoppedDetector(*args)
