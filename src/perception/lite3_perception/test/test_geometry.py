"""P2 G1: points in boxes, clustering and the survivor height check."""

import math

import numpy as np
import pytest

from lite3_perception.core.geometry import (
    Box, check_survivor, euclidean_clusters, nearest_cluster, points_in_box,
    REJECT_TOP_TOO_HIGH, survivor_top_height)
from lite3_perception.core.projection import (
    apply, apply_ray, CameraModel, horizontal_distance, invert, rpy_matrix)

K = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
CAMERA = CameraModel.from_camera_info(640, 480, K, [], 'plumb_bob')
CAMERA_HEIGHT = 0.4
WALL_X = 2.0
WALL_TOP = 0.45
MAX_TOP = 0.6


def _camera_to_arena():
    """Level camera at (0, 0, CAMERA_HEIGHT) facing +x."""
    optical_to_body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0],
                                [0.0, -1.0, 0.0]])
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(0.0, 0.0, 0.0) @ optical_to_body
    t[:3, 3] = [0.0, 0.0, CAMERA_HEIGHT]
    return t


def _plane(x, y_range, z_range, step=0.02):
    ys = np.arange(y_range[0], y_range[1] + 1e-9, step)
    zs = np.arange(z_range[0], z_range[1] + 1e-9, step)
    return np.array([(x, y, z) for y in ys for z in zs])


def _scene():
    wall = _plane(WALL_X, (-1.0, 1.0), (0.0, WALL_TOP))
    # A person 2 m behind the wall; the lidar sees the part above the wall.
    person = _plane(WALL_X + 2.0, (-0.2, 0.2), (WALL_TOP + 0.3, 1.7))
    return np.vstack([wall, person])


def _box_around(points_arena, t_cam_arena):
    uv, _ = CAMERA.project(apply(invert(t_cam_arena), points_arena))
    lo, hi = uv.min(axis=0), uv.max(axis=0)
    return Box((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[0] - lo[0],
               hi[1] - lo[1])


def _locate(box, t_cam_arena, cloud_arena, shrink=0.1):
    """Spec 9.2 and 9.3 on synthetic data: (position, range, top height)."""
    cloud_cam = apply(invert(t_cam_arena), cloud_arena)
    uv, in_front = CAMERA.project(cloud_cam)
    mask = points_in_box(uv, in_front, box.shrunk(shrink))
    cluster = nearest_cluster(cloud_cam[mask], np.zeros(3), 0.1, 5)
    assert cluster is not None
    position = apply(t_cam_arena, cluster.mean(axis=0)[None, :])[0]
    camera_position = t_cam_arena[:3, 3]
    range_m = horizontal_distance(camera_position, position)
    origin, direction = apply_ray(t_cam_arena, np.zeros(3),
                                  CAMERA.pixel_ray(*box.top_centre()))
    return position, range_m, survivor_top_height(origin, direction, range_m)


def test_print_on_wall_accepted():
    t = _camera_to_arena()
    print_corners = np.array([[WALL_X, -0.1, 0.05], [WALL_X, 0.1, 0.35]])
    position, range_m, top = _locate(_box_around(print_corners, t), t, _scene())
    assert position[0] == pytest.approx(WALL_X, abs=0.01)
    assert range_m == pytest.approx(WALL_X, abs=0.01)
    assert top == pytest.approx(0.35, abs=0.01)
    assert check_survivor(top, MAX_TOP) == (True, '')


def test_person_behind_wall_rejected():
    t = _camera_to_arena()
    person_extent = np.array([[WALL_X + 2.0, -0.2, 0.0],
                              [WALL_X + 2.0, 0.2, 1.7]])
    position, range_m, top = _locate(_box_around(person_extent, t), t,
                                     _scene())
    # Placed on the wall, the nearest cluster in the box (spec 9.3).
    assert position[0] == pytest.approx(WALL_X, abs=0.01)
    # Head ray at the wall's range: 0.4 + (1.7 - 0.4) * 2 / 4 = 1.05 m.
    assert top == pytest.approx(1.05, abs=0.02)
    assert check_survivor(top, MAX_TOP) == (False, REJECT_TOP_TOO_HIGH)


def test_unknown_height_is_not_rejected():
    assert check_survivor(math.nan, MAX_TOP) == (True, '')
    assert math.isnan(survivor_top_height(np.zeros(3), np.array([1.0, 0, 0]),
                                          math.nan))
    assert math.isnan(survivor_top_height(np.zeros(3), np.array([0, 0, 1.0]),
                                          2.0))


def test_box_shrink_and_edges():
    box = Box(100.0, 50.0, 40.0, 20.0)
    small = box.shrunk(0.1)
    assert (small.w, small.h) == pytest.approx((36.0, 18.0))
    assert box.top_centre() == (100.0, 40.0)
    assert box.bottom_centre() == (100.0, 60.0)
    uv = np.array([[100.0, 50.0], [119.0, 59.0], [121.0, 50.0], [100.0, np.nan]])
    valid = np.array([True, True, True, True])
    assert points_in_box(uv, valid, box).tolist() == [True, True, False, False]
    valid[0] = False
    assert points_in_box(uv, valid, box).tolist() == [False, True, False, False]


def test_two_clusters_nearest_wins():
    near = _plane(1.0, (-0.1, 0.1), (0.0, 0.2))
    far = _plane(3.0, (-0.5, 0.5), (0.0, 0.5))
    points = np.vstack([far, near])
    clusters = euclidean_clusters(points, 0.1, 5)
    assert len(clusters) == 2
    nearest = nearest_cluster(points, np.zeros(3), 0.1, 5)
    assert np.allclose(nearest[:, 0], 1.0)


def test_small_clusters_and_empty_input():
    stray = np.array([[1.0, 0.0, 0.0], [1.0, 0.05, 0.0]])
    assert euclidean_clusters(stray, 0.1, 5) == []
    assert nearest_cluster(stray, np.zeros(3), 0.1, 5) is None
    assert nearest_cluster(np.zeros((0, 3)), np.zeros(3), 0.1, 5) is None
    # Isolated points: no pairs at all.
    lone = np.array([[0.0, 0, 0], [5.0, 0, 0], [10.0, 0, 0]])
    assert euclidean_clusters(lone, 0.1, 1) and len(
        euclidean_clusters(lone, 0.1, 1)) == 3


def test_floor_plane_fit_gives_height_and_tilt():
    from lite3_perception.core.geometry import fit_floor_plane
    rng = np.random.default_rng(1)
    xy = rng.uniform(-2.0, 2.0, size=(3000, 2))
    tilt = math.radians(2.0)
    # Floor 0.32 m below the origin, tilted 2 deg about y, 5 mm noise.
    z = -0.32 + xy[:, 0] * math.tan(tilt) + rng.normal(0, 0.005, 3000)
    clutter = rng.uniform([-2, -2, -0.3], [2, 2, 0.0], size=(300, 3))
    normal, d, inliers = fit_floor_plane(
        np.vstack([np.column_stack([xy, z]), clutter]))
    assert -d == pytest.approx(0.32, abs=0.005)
    assert math.degrees(math.acos(normal[2])) == pytest.approx(2.0, abs=0.3)
    assert inliers > 2500
    assert fit_floor_plane(np.zeros((2, 3))) is None


def test_floor_fit_ignores_a_bigger_wall():
    from lite3_perception.core.geometry import fit_floor_plane
    rng = np.random.default_rng(2)
    # Floor 0.15 m below the origin, and a wall below base height with
    # more points than any horizontal slice; similar point density.
    floor = np.column_stack([rng.uniform(-2, 2, (4000, 2)),
                             np.full(4000, -0.15)])
    wall = np.column_stack([np.full(3000, 1.0), rng.uniform(-2, 2, 3000),
                            rng.uniform(-0.15, -0.02, 3000)])
    normal, d, _ = fit_floor_plane(np.vstack([floor, wall]), max_tilt_deg=15)
    assert -d == pytest.approx(0.15, abs=0.005)
    assert normal[2] > 0.99
