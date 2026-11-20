"""Tests for core/arena_frame.py: map -> arena from a start pose (P3 G2)."""

import math

from lite3_mission.core.arena_frame import (
    StationaryDetector, arena_from_start_pose)
import numpy as np
import pytest


@pytest.mark.parametrize('pose', [(0.0, 0.0, 0.0), (1.2, -0.4, 0.7),
                                  (-3.0, 2.5, -2.9), (0.3, 0.1, 7.0)])
def test_start_pose_maps_to_arena_origin(pose):
    tf = arena_from_start_pose(*pose)
    ax, ay = tf.inverse().apply(pose[0], pose[1])
    assert float(ax) == pytest.approx(0.0, abs=1e-9)
    assert float(ay) == pytest.approx(0.0, abs=1e-9)
    assert -math.pi <= tf.yaw <= math.pi


def test_yaw_only_and_forward_is_plus_x():
    tf = arena_from_start_pose(1.0, 2.0, math.pi / 2)
    # One metre ahead of the robot at start (map +y here) is arena (1, 0).
    ax, ay = tf.inverse().apply(1.0, 3.0)
    assert (float(ax), float(ay)) == pytest.approx((1.0, 0.0))
    # Left of the robot is arena +y.
    ax, ay = tf.inverse().apply(0.0, 2.0)
    assert (float(ax), float(ay)) == pytest.approx((0.0, 1.0))


def test_round_trip_arrays():
    tf = arena_from_start_pose(0.5, -1.5, 0.3)
    px, py = np.array([0.0, 1.0, -2.0]), np.array([0.0, 4.0, 1.0])
    bx, by = tf.apply(*tf.inverse().apply(px, py))
    assert np.allclose(bx, px) and np.allclose(by, py)


def test_stationary_detector():
    det = StationaryDetector(0.02, 1.0)
    assert not det.update(0.0, 0.0)
    assert not det.update(0.9, 0.01)
    assert det.update(1.0, 0.0)
    assert not det.update(1.1, 0.05)        # moved: restart
    assert not det.update(1.5, 0.0)
    assert det.update(2.5, 0.0)
    assert not det.update(2.6, float('nan'))


def test_stationary_detector_rejects_bad_params():
    with pytest.raises(ValueError):
        StationaryDetector(0.0, 1.0)
