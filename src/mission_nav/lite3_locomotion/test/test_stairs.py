"""Tests for core/tof_geometry.py and core/stairs.py (P4 gate G1)."""

import math

from lite3_locomotion.core.stairs import (
    abort_reason, corridor_ahead, ExitDetector, level_floor, lidar_verdict,
    lineup_error, rise_distance, StairsParams, STEP, stepped_profile,
    tof_verdict, UNSURE, WALL)
from lite3_locomotion.core.tof_geometry import (
    Box, cast, points_level, ToFMount, zone_rays)
import numpy as np
import pytest

BASE_H = 0.30
MOUNT = ToFMount(xyz=(0.30, 0.0, -0.05), pitch=math.radians(40))
P = StairsParams()


def scene(boxes=(), roll=0.0, pitch=0.0, mount=MOUNT):
    r = cast(mount, roll, pitch, BASE_H, boxes)
    return r, points_level(r, mount, roll, pitch, BASE_H)


def test_rays_unit_and_symmetric():
    rays = zone_rays(MOUNT)
    assert rays.shape == (64, 3)
    assert np.allclose(np.linalg.norm(rays, axis=1), 1.0)
    assert rays[0, 1] > 0 and rays[0, 2] > 0          # row 0 top, col 0 left
    assert rays[63, 1] < 0 and rays[63, 2] < 0


@pytest.mark.parametrize('radial', [True, False])
def test_flat_floor_round_trip(radial):
    m = ToFMount(MOUNT.xyz, MOUNT.pitch, radial=radial)
    r, pts = scene(mount=m)
    v = pts[~np.isnan(pts).any(axis=1)]
    assert len(v) >= 48
    assert np.allclose(v[:, 2], 0.0, atol=1e-9)
    assert level_floor(pts, P) is True
    assert stepped_profile(pts, P) is False


def test_tilted_body_still_level():
    _, pts = scene(roll=0.05, pitch=-0.08)
    v = pts[~np.isnan(pts).any(axis=1)]
    assert np.allclose(v[:, 2], 0.0, atol=1e-9)


def test_step_ahead_detected():
    step = Box(0.75, 3.0, -2.0, 2.0, 0.15)
    _, pts = scene([step])
    assert stepped_profile(pts, P) is True
    assert level_floor(pts, P) is False


def test_low_bump_is_not_a_step():
    _, pts = scene([Box(0.75, 3.0, -2.0, 2.0, 0.02)])
    assert stepped_profile(pts, P) is False


def test_step_behind_floor_only():
    """Raised zones nearer than the floor zones are not a rise ahead."""
    pts = np.array([[0.4, 0.0, 0.15]] * 10 + [[0.9, 0.0, 0.0]] * 20)
    assert stepped_profile(pts, P) is False


def test_lineup_sign():
    left_near = [Box(0.70, 3.0, 0.0, 2.0, 0.15), Box(0.90, 3.0, -2.0, 0.0, 0.15)]
    r, _ = scene(left_near)
    err = lineup_error(r, 8, [0, 1], [6, 7])
    assert err is not None and err < -P.lineup_tol_m
    r, _ = scene([Box(0.8, 3.0, -2.0, 2.0, 0.15)])
    assert abs(lineup_error(r, 8, [0, 1], [6, 7])) < P.lineup_tol_m


def test_too_few_zones_no_decision():
    pts = np.full((64, 3), np.nan)
    assert stepped_profile(pts, P) is None
    assert level_floor(pts, P) is None
    assert lineup_error([math.nan] * 64, 8, [0], [7]) is None


def test_exit_needs_consecutive_level_frames_and_small_pitch():
    det = ExitDetector(P)
    _, flat = scene()
    _, step = scene([Box(0.55, 3.0, -2.0, 2.0, 0.15)])
    # Level floor before the climb does not count.
    for _ in range(2 * P.exit_level_frames):
        assert det.update(flat, 0.0) is False
    assert det.update(flat, 0.3) is False            # tilted on the steps
    for _ in range(P.exit_level_frames - 1):
        assert det.update(flat, 0.0) is False
    assert det.update(step, 0.0) is False            # resets the count
    for _ in range(P.exit_level_frames - 1):
        assert det.update(flat, 0.0) is False
    assert det.update(flat, 0.2) is False            # pitch too large
    for _ in range(P.exit_level_frames):
        done = det.update(flat, 0.0)
    assert done is True


def test_abort_reasons():
    assert abort_reason(0.0, 0.0, 1.0, P) == ''
    assert 'heading' in abort_reason(0.3, 0.0, 1.0, P)
    assert 'heading' in abort_reason(2 * math.pi - 0.3, 0.0, 1.0, P)
    assert abort_reason(2 * math.pi - 0.1, 0.0, 1.0, P) == ''   # wraps
    assert 'pitch' in abort_reason(0.0, -0.7, 1.0, P)
    assert 'timeout' in abort_reason(0.0, 0.0, 31.0, P)


def test_rise_distance_is_the_riser_face():
    _, pts = scene([Box(0.75, 3.0, -2.0, 2.0, 0.15)])
    assert rise_distance(pts, P) == pytest.approx(0.75, abs=0.03)
    _, flat = scene()
    assert rise_distance(flat, P) is None


def test_corridor_keeps_points_straight_ahead():
    xy = np.array([[0.8, 0.0], [0.9, 0.14], [0.7, 0.3], [-0.6, 0.0],
                   [1.5, -0.1]])
    assert sorted(corridor_ahead(xy, 0.15)) == [0.8, 0.9, 1.5]
    assert len(corridor_ahead(np.empty((0, 2)), 0.15)) == 0


def test_lidar_verdict_step_wall_unsure():
    wall = np.full(P.scan_wall_min_hits, 0.76)
    assert lidar_verdict(0.75, wall, P) == WALL
    assert lidar_verdict(0.75, np.full(20, 1.03), P) == STEP    # next riser
    assert lidar_verdict(0.75, np.empty(0), P) == STEP
    # A few stray returns are not a wall.
    assert lidar_verdict(0.75, wall[:P.scan_wall_min_hits - 1], P) == STEP
    # Nearer than the slice can show a wall: no verdict.
    assert lidar_verdict(0.47, np.empty(0), P) == UNSURE
    assert lidar_verdict(None, wall, P) == UNSURE


@pytest.mark.parametrize('dist', [0.36, 0.42, 0.50])
def test_tof_verdict_near_step_and_wall(dist):
    _, step = scene([Box(dist, dist + 0.20, -2.0, 2.0, 0.15),
                     Box(dist + 0.20, 3.0, -2.0, 2.0, 0.27)])
    assert tof_verdict(step, rise_distance(step, P), P) == STEP
    _, wall = scene([Box(dist, 3.0, -2.0, 2.0, 0.56)])
    assert tof_verdict(wall, rise_distance(wall, P), P) == WALL


def test_tof_verdict_unsure_far_away_or_without_a_rise():
    _, step = scene([Box(0.80, 3.0, -2.0, 2.0, 0.15)])
    assert tof_verdict(step, rise_distance(step, P), P) == UNSURE
    _, flat = scene()
    assert tof_verdict(flat, None, P) == UNSURE


def test_exit_with_the_wall_of_the_next_cell_in_view():
    # Stepping off the last step in a 1 m cell: floor near the robot, the
    # cell's far wall 0.75 m ahead. Only the near zones are judged.
    det = ExitDetector(P)
    _, wall_ahead = scene([Box(0.75, 3.0, -2.0, 2.0, 0.56)])
    det.update(wall_ahead, 0.3)
    done = False
    for _ in range(P.exit_level_frames):
        done = det.update(wall_ahead, 0.0)
    assert done is True
