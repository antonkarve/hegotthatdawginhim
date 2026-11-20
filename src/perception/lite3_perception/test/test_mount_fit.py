"""Tests for core/mount_fit.py (P2 task 7)."""

import cv2
import numpy as np
import pytest

from lite3_perception.core.mount_fit import (
    alignment_score, edge_distance, fit_mount, lidar_edges,
    optical_from_parent)
from lite3_perception.core.projection import apply, CameraModel

MODEL = CameraModel.from_camera_info(
    640, 480, [400.0, 0, 320.0, 0, 400.0, 240.0, 0, 0, 1],
    [0.0] * 5, 'plumb_bob')


def _grid(x, ys, zs):
    yy, zz = np.meshgrid(ys, zs)
    return np.column_stack([np.full(yy.size, x), yy.ravel(), zz.ravel()])


def test_lidar_edges_finds_near_outline_only():
    step = 0.01
    coarse = np.arange(-1.5, 1.5, 3 * step)
    wall = _grid(3.0, coarse, coarse)
    wall = wall[(np.abs(wall[:, 1]) > 0.62) | (np.abs(wall[:, 2]) > 0.62)]
    box = _grid(1.0, np.arange(-0.2, 0.2 + 1e-9, step),
                np.arange(-0.2, 0.2 + 1e-9, step))
    edges = lidar_edges(np.vstack([wall, box]), angle_rad=0.03)
    assert len(edges)
    assert np.allclose(edges[:, 0], 1.0)
    # On the box's outline, not inside it.
    border = np.maximum(np.abs(edges[:, 1]), np.abs(edges[:, 2]))
    assert border.min() > 0.2 - 0.05


def test_lidar_edges_empty_and_flat():
    assert lidar_edges(np.zeros((0, 3))).shape == (0, 3)
    flat = _grid(2.0, np.arange(-1, 1, 0.02), np.arange(-1, 1, 0.02))
    assert lidar_edges(flat).shape == (0, 3)


def test_edge_distance_zero_on_edge():
    img = np.zeros((50, 60), np.uint8)
    img[:, 30:] = 255
    d = edge_distance(img)
    assert d[25, 29:31].min() == 0
    assert d[25, 5] > 20


def test_optical_axis_follows_mount_yaw():
    t = optical_from_parent([0.0, 0.1, 0.0], [0.0, 0.0, 90.0])
    # A point 1 m to the parent's left, level with the lens, is straight ahead.
    p = apply(t, np.array([[0.0, 1.1, 0.0]]))[0]
    assert p == pytest.approx([0.0, 0.0, 1.0], abs=1e-9)
    # Positive pitch points the lens down: a point ahead looks higher.
    t = optical_from_parent([0.0, 0.0, 0.0], [0.0, 10.0, 0.0])
    assert apply(t, np.array([[1.0, 0.0, 0.0]]))[0][1] < 0


def _scene(true_xyz, true_rpy):
    """
    Boards facing a camera that looks along +y, drawn as bright rectangles.

    The lidar edge points are the boards' outlines, which are step edges in
    the image, as for real objects in front of a farther background.
    """
    boards = [(-0.9, -0.5, -0.4, 0.3, 2.0), (-0.2, 0.3, 0.0, 0.45, 1.5),
              (0.5, 0.9, -0.5, -0.1, 2.5), (0.2, 0.6, 0.2, 0.5, 3.0),
              (-0.8, -0.3, 0.35, 0.6, 2.8)]
    t = optical_from_parent(true_xyz, true_rpy)
    img = np.full((480, 640), 40, np.uint8)
    outlines = []
    for x0, x1, z0, z1, y in sorted(boards, key=lambda b: -b[4]):
        corners = np.array([[x0, y, z0], [x1, y, z0], [x1, y, z1],
                            [x0, y, z1]])
        uv, _ = MODEL.project(apply(t, corners))
        cv2.fillConvexPoly(img, np.round(uv).astype(np.int32), 200)
        for a, b in zip(corners, np.roll(corners, -1, axis=0)):
            s = np.linspace(0.0, 1.0, 40)[:, None]
            outlines.append(a + s * (b - a))
    return [(np.vstack(outlines), edge_distance(img))]


def test_score_is_highest_at_true_mount():
    xyz, rpy = (-0.04, 0.09, 0.08), (1.0, -3.0, 89.0)
    frames = _scene(xyz, rpy)
    best = alignment_score(MODEL, optical_from_parent(xyz, rpy), frames)
    off = alignment_score(MODEL, optical_from_parent(xyz, (1.0, 0.0, 89.0)),
                          frames)
    assert best > 0.5 > off


def test_fit_recovers_rotation_from_tape_start():
    xyz, rpy = (-0.04, 0.09, 0.08), (1.5, -3.0, 88.5)
    frames = _scene(xyz, rpy)

    def score(t, r):
        return alignment_score(MODEL, optical_from_parent(t, r), frames)

    fit = fit_mount(score, xyz, (0.0, 0.0, 90.0))
    assert fit.xyz == pytest.approx(xyz)
    assert fit.rpy_deg == pytest.approx(rpy, abs=0.3)


def test_fit_translation_stays_within_bound():
    def score(t, r):
        return -abs(t[0] - 1.0)          # pulls x far from the start

    fit = fit_mount(score, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
                    trans_steps_m=(0.02, 0.01), rot_steps_deg=(1.0, 0.5),
                    max_shift_m=0.05)
    assert fit.xyz[0] == pytest.approx(0.05)
