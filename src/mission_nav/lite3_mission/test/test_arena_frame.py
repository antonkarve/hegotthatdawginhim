"""Tests for core/arena_frame.py: map -> arena from a start pose (P3 G2)."""

import math

from lite3_mission.core.arena_frame import (
    arena_from_start_pose, refine_arena_frame, RefineParams,
    StationaryDetector, wall_shift)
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


# Refinement to the walls (owner, 2026-11-21).

def _walls(spec_fn, arena_in_world):
    import arenas
    from lite3_mission.core.grid import GridThresholds
    g = arenas.render(spec_fn(), arena_in_world=arena_in_world,
                      lab_wall=False)
    r, c = np.nonzero(g.occupied(GridThresholds()))
    x, y = g.to_world(r, c)
    return np.column_stack([x, y]), g.resolution


RP = RefineParams(pitch=1.02, radius_m=4.0, max_yaw_rad=math.radians(20),
                  max_shift_m=0.3, min_points=200)


@pytest.mark.parametrize('yaw_deg', [0.0, 10.0, -17.0])
def test_refine_recovers_yaw_and_offset(yaw_deg):
    import arenas
    truth = arena_from_start_pose(0.0, 0.0, math.radians(yaw_deg))
    occ, res = _walls(arenas.arena_a, truth)
    start = arena_from_start_pose(0.15, -0.12, 0.0)     # placed off-centre, square to world
    tf, info = refine_arena_frame(occ, start, RP, res)
    assert info['yaw_applied'] and info['shift_applied'], info
    assert math.degrees(abs(tf.yaw - truth.yaw)) < 1.0
    assert abs(tf.x - truth.x) < 0.04 and abs(tf.y - truth.y) < 0.04


def test_refine_leaves_yaw_beyond_limit():
    import arenas
    truth = arena_from_start_pose(0.0, 0.0, math.radians(30.0))
    occ, res = _walls(arenas.arena_a, truth)
    start = arena_from_start_pose(0.0, 0.0, 0.0)
    tf, info = refine_arena_frame(occ, start, RP, res)
    assert not info['yaw_applied']
    assert tf.yaw == pytest.approx(0.0)


def test_refine_needs_enough_points():
    start = arena_from_start_pose(1.0, 2.0, 0.3)
    tf, info = refine_arena_frame(np.zeros((10, 2)), start, RP, 0.05)
    assert tf == start and 'reason' in info
    tf, info = refine_arena_frame(np.zeros((0, 2)), start, RP, 0.05)
    assert tf == start


def test_wall_shift_puts_walls_on_boundaries():
    walls = np.array([0.31, 0.31 + 1.02, 0.31 - 1.02, 0.31 + 2.04])
    du = wall_shift(walls, 1.02)
    assert ((walls - du) % 1.02) == pytest.approx([0.51] * 4, abs=1e-6)
