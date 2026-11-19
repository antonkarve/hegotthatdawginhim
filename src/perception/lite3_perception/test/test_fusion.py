"""P2 G1: locating one frame's detections (core/fusion.py)."""

import math

import numpy as np
import pytest

from lite3_perception.core.fusion import Detection, FusionParams, locate_frame
from lite3_perception.core.geometry import Box, REJECT_TOP_TOO_HIGH
from lite3_perception.core.projection import (
    apply, CameraModel, invert, rpy_matrix)

K = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
CAMERA = CameraModel.from_camera_info(640, 480, K, [], 'plumb_bob')
HEIGHT = 0.4
WALL_X = 2.0
PARAMS = FusionParams(
    box_shrink=0.1, cluster_tolerance_m=0.1, min_cluster_points=5,
    survivor_max_top_height_m=0.6,
    height_check_classes=frozenset({'survivor'}),
    floor_ray_classes=frozenset({'uneven_terrain'}),
    floor_point_classes=frozenset({'stairs'}))


def camera_to_arena(height=HEIGHT, pitch_deg=0.0):
    """Optical frame -> arena for a camera at (0, 0, height) facing +x."""
    optical_to_body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0],
                                [0.0, -1.0, 0.0]])
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(0.0, math.radians(pitch_deg), 0.0) @ optical_to_body
    t[:3, 3] = [0.0, 0.0, height]
    return t


def plane(x, y_range, z_range, step=0.02):
    """Grid of points on the plane x = const."""
    ys = np.arange(y_range[0], y_range[1] + 1e-9, step)
    zs = np.arange(z_range[0], z_range[1] + 1e-9, step)
    return np.array([(x, y, z) for y in ys for z in zs])


def scene():
    """Return a 0.45 m wall at x = 2 and a person 2 m behind it."""
    return np.vstack([plane(WALL_X, (-1.0, 1.0), (0.0, 0.45)),
                      plane(WALL_X + 2.0, (-0.2, 0.2), (0.75, 1.7))])


def box_around(corners_arena, t):
    """Pixel box around arena points seen by the camera at t."""
    uv, _ = CAMERA.project(apply(invert(t), corners_arena))
    lo, hi = uv.min(axis=0), uv.max(axis=0)
    return Box((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[0] - lo[0],
               hi[1] - lo[1])


def _run(detections, t=None, cloud=None):
    t = camera_to_arena() if t is None else t
    cloud = scene() if cloud is None else cloud
    return locate_frame(detections, CAMERA, t, apply(invert(t), cloud),
                        PARAMS)


def test_survivor_print_and_person_behind_wall():
    t = camera_to_arena()
    print_box = box_around(np.array([[WALL_X, -0.1, 0.05],
                                     [WALL_X, 0.1, 0.35]]), t)
    person_box = box_around(np.array([[WALL_X + 2, -0.2, 0.0],
                                      [WALL_X + 2, 0.2, 1.7]]), t)
    out = _run([Detection('survivor', 0.8, print_box),
                Detection('survivor', 0.9, person_box)], t)
    printed, person = out
    assert printed.has_position and printed.valid
    assert printed.position[0] == pytest.approx(WALL_X, abs=0.02)
    assert printed.range_m == pytest.approx(WALL_X, abs=0.02)
    assert printed.top_height_m == pytest.approx(0.35, abs=0.01)
    assert printed.camera_position == pytest.approx((0.0, 0.0, HEIGHT))
    assert not printed.has_floor_position
    assert person.has_position and not person.valid
    assert person.reject_reason == REJECT_TOP_TOO_HIGH
    assert person.top_height_m == pytest.approx(1.05, abs=0.02)


def test_uneven_terrain_uses_floor_ray():
    t = camera_to_arena(pitch_deg=20.0)
    # A low block 1.0-1.2 m ahead: its box's bottom edge is on the floor.
    box = box_around(np.array([[1.0, -0.15, 0.0], [1.0, 0.15, 0.08]]), t)
    (located,) = _run([Detection('uneven_terrain', 0.7, box)], t,
                      cloud=np.zeros((0, 3)))
    assert located.has_position and located.has_floor_position
    assert located.position == pytest.approx((1.0, 0.0, 0.0), abs=0.01)
    assert located.floor_position == located.position
    assert math.isnan(located.top_height_m)


def test_stairs_get_lidar_position_and_floor_point():
    t = camera_to_arena(pitch_deg=10.0)
    steps = plane(1.5, (-0.3, 0.3), (0.0, 0.3))
    box = box_around(np.array([[1.5, -0.3, 0.0], [1.5, 0.3, 0.3]]), t)
    (located,) = _run([Detection('stairs', 0.6, box)], t, cloud=steps)
    assert located.has_position
    assert located.position[0] == pytest.approx(1.5, abs=0.02)
    assert located.has_floor_position
    assert located.floor_position[0] == pytest.approx(1.5, abs=0.02)
    assert located.floor_position[2] == pytest.approx(0.0, abs=1e-9)


def test_no_points_means_no_position_and_no_rejection():
    t = camera_to_arena()
    box = box_around(np.array([[WALL_X, -0.1, 0.05], [WALL_X, 0.1, 0.35]]), t)
    (located,) = _run([Detection('survivor', 0.8, box)], t,
                      cloud=np.zeros((0, 3)))
    assert not located.has_position
    assert math.isnan(located.range_m) and math.isnan(located.top_height_m)
    assert located.valid


def test_empty_frame():
    assert _run([]) == []
