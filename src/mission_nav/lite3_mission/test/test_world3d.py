"""Tests for test/world3d.py (the 2.5D simulation world)."""

import math
import time

import arenas
import numpy as np
import pytest
from world3d import (
    HeightWorld, LAB_FLOORS, lidar_rays, stairs_minus_x, WALL_HEIGHT_M)

LAB = HeightWorld(arenas.render(arenas.arena_lab()), LAB_FLOORS)


def test_heights_floor_wall_stairs():
    assert LAB.height(np.array([0.0]), np.array([0.0]))[0] == 0.0
    # Interior wall between (0, 0) and (0, 1) at y = 0.51.
    assert LAB.height(np.array([0.0]), np.array([0.51]))[0] == \
        pytest.approx(WALL_HEIGHT_M)
    h = stairs_minus_x(np.array([0.4, 0.2, 0.0, -0.2, -0.4, -0.6]),
                       np.zeros(6))
    assert list(np.round(h, 2)) == [0.15, 0.27, 0.39, 0.27, 0.15, 0.0]


def test_ray_down_hits_floor_at_height():
    r = LAB.cast(np.array([0.0, 0.0, 0.45]), np.array([[0.0, 0.0, -1.0]]),
                 2.0, 0.01)
    assert r[0] == pytest.approx(0.45, abs=0.011)


def test_horizontal_ray_hits_wall():
    # From the start facing -y: the outer wall centre is at y = -0.51; its
    # face is 0.02 m nearer, on 0.05 m pixels.
    r = LAB.cast(np.array([0.0, 0.0, 0.3]), np.array([[0.0, -1.0, 0.0]]),
                 3.0, 0.01)
    assert r[0] == pytest.approx(0.48, abs=0.05)


def test_ray_over_the_walls_escapes():
    r = LAB.cast(np.array([0.0, 0.0, 0.7]), np.array([[1.0, 0.0, 0.0]]),
                 3.0, 0.02)
    assert math.isinf(r[0])


def test_ground_pose_signs():
    flat = LAB.ground_pose(0.0, 0.0, 0.0, 0.285, 0.195)
    assert flat == pytest.approx((0.0, 0.0, 0.0))
    # Facing +x with the front feet on the first stairs step: nose up.
    _, roll, pitch = LAB.ground_pose(0.1, 2 * 1.02, math.pi, 0.285, 0.195)
    assert pitch < 0 and abs(roll) < 1e-6


def test_cast_speed():
    rays = lidar_rays()
    t = time.perf_counter()
    r = LAB.cast(np.array([0.0, 0.0, 0.45]), rays, 6.0, 0.03)
    dt = time.perf_counter() - t
    assert len(r) == len(rays) == 360 * 30
    assert dt < 1.0, f'{dt:.2f} s per scan'
