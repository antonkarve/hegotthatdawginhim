"""
P2 G7: intrinsic calibration on synthetic checkerboard images.

Each image is rendered by casting every pixel's ray through a known camera
onto the board plane, so the true intrinsics are known exactly.
"""

import math

import cv2
import numpy as np
import pytest

from lite3_perception.core.intrinsics import (
    board_points, calibrate, camera_info_yaml, choose, find_corners,
    is_still, select_views, sharpness, thin_views, View)
from lite3_perception.core.projection import CameraModel, rpy_matrix

COLS, ROWS, SQUARE = 7, 9, 0.02
SUPERSAMPLE = 2


def _render(cam: CameraModel, rot: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Grey image of the board at pose (rot, t) in the optical frame."""
    w, h = cam.width * SUPERSAMPLE, cam.height * SUPERSAMPLE
    k = cam.k.copy()
    k[:2] *= SUPERSAMPLE
    k[0, 2] += (SUPERSAMPLE - 1) / 2.0
    k[1, 2] += (SUPERSAMPLE - 1) / 2.0
    big = CameraModel(w, h, k, cam.d, cam.distortion_model)
    u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
    rays = big.pixel_rays(np.column_stack([u.ravel(), v.ravel()]))
    normal = rot[:, 2]
    s = (normal @ t) / (rays @ normal)
    hit = rays * s[:, None]
    local = (hit - t) @ rot
    x, y = local[:, 0], local[:, 1]
    inside = ((x > -SQUARE) & (x < COLS * SQUARE) & (y > -SQUARE)
              & (y < ROWS * SQUARE) & (s > 0))
    margin = ((x > -2 * SQUARE) & (x < (COLS + 1) * SQUARE)
              & (y > -2 * SQUARE) & (y < (ROWS + 1) * SQUARE) & (s > 0))
    parity = (np.floor(x / SQUARE) + np.floor(y / SQUARE)) % 2 == 0
    img = np.full(x.shape, 128.0)
    img[margin] = 230.0
    img[inside & parity] = 20.0
    img[inside & ~parity] = 230.0
    img = img.reshape(h, w)
    return cv2.resize(img, (cam.width, cam.height),
                      interpolation=cv2.INTER_AREA).astype(np.uint8)


def _poses(cam: CameraModel, n: int, seed: int):
    """Board poses with every corner inside the image."""
    rng = np.random.default_rng(seed)
    board = board_points(COLS, ROWS, SQUARE).astype(np.float64)
    centre = board.mean(axis=0)
    poses = []
    while len(poses) < n:
        rot = rpy_matrix(*np.radians(rng.uniform([-35, -35, -30],
                                                 [35, 35, 30])))
        depth = rng.uniform(0.25, 0.6)
        half = math.tan(math.radians(25)) * depth
        target = np.array([rng.uniform(-half, half),
                           rng.uniform(-half * 0.7, half * 0.7), depth])
        t = target - rot @ centre
        uv, ok = cam.project(board @ rot.T + t)
        m = 15
        if ok.all() and (uv[:, 0] > m).all() and (uv[:, 0] < cam.width - m).all() \
                and (uv[:, 1] > m).all() and (uv[:, 1] < cam.height - m).all():
            poses.append((rot, t))
    return poses


def _views(cam, n, seed):
    views = []
    for i, (rot, t) in enumerate(_poses(cam, n, seed)):
        img = _render(cam, rot, t)
        corners = find_corners(img, COLS, ROWS)
        if corners is not None:
            views.append(View(float(i), corners, sharpness(img)))
    return views


PINHOLE = CameraModel.from_camera_info(
    640, 480, [520.0, 0, 322.0, 0, 518.0, 238.0, 0, 0, 1],
    [-0.25, 0.08, 0.0005, -0.0003, -0.01], 'plumb_bob')
FISHEYE = CameraModel.from_camera_info(
    960, 540, [330.0, 0, 478.0, 0, 331.0, 272.0, 0, 0, 1],
    [0.04, -0.01, 0.002, -0.0005], 'equidistant')


@pytest.mark.parametrize('cam, model', [(PINHOLE, 'plumb_bob'),
                                        (FISHEYE, 'equidistant')])
def test_focal_length_recovered_within_one_percent(cam, model):
    views = _views(cam, 18, seed=3)
    assert len(views) >= 15
    cal = calibrate(model, board_points(COLS, ROWS, SQUARE), views,
                    cam.width, cam.height)
    assert cal.k[0, 0] == pytest.approx(cam.k[0, 0], rel=0.01)
    assert cal.k[1, 1] == pytest.approx(cam.k[1, 1], rel=0.01)
    assert cal.k[0, 2] == pytest.approx(cam.k[0, 2], abs=3.0)
    assert cal.k[1, 2] == pytest.approx(cam.k[1, 2], abs=3.0)
    assert cal.test_rms < 0.5


def test_fixed_distortion_kept_and_focal_length_recovered():
    views = _views(PINHOLE, 18, seed=5)
    board = board_points(COLS, ROWS, SQUARE)
    cal = calibrate('plumb_bob', board, views, PINHOLE.width, PINHOLE.height,
                    fixed_d=PINHOLE.d)
    assert cal.d == pytest.approx(PINHOLE.d)
    assert cal.k[0, 0] == pytest.approx(PINHOLE.k[0, 0], rel=0.01)
    assert cal.k[0, 2] == pytest.approx(PINHOLE.k[0, 2], abs=3.0)
    with pytest.raises(ValueError):
        calibrate('equidistant', board, views, PINHOLE.width, PINHOLE.height,
                  fixed_d=PINHOLE.d)


def test_choose_prefers_simple_model_unless_clearly_better():
    from lite3_perception.core.intrinsics import Calibration
    k, d = np.eye(3), np.zeros(5)
    plumb = Calibration('plumb_bob', k, d, 0.30, 0.40, 20)
    rational = Calibration('rational_polynomial', k, np.zeros(8), 0.25, 0.38,
                           20)
    fish = Calibration('equidistant', k, np.zeros(4), 0.20, 0.30, 20)
    assert choose([plumb, rational]).model == 'plumb_bob'
    assert choose([plumb, rational, fish]).model == 'equidistant'


def test_select_views_spreads_and_caps():
    corners = board_points(COLS, ROWS, SQUARE)[:, :2] * 2000 + 20
    views = [View(0.0, corners, 1.0), View(1.0, corners + 0.5, 5.0),
             View(2.0, corners + [450.0, 300.0], 2.0)]
    chosen = select_views(views, 640, 480, max_views=10)
    assert len(chosen) == 2
    assert chosen[0].sharpness == 5.0
    assert len(select_views(views, 640, 480, max_views=1)) == 1


def test_thin_views_keeps_spacing_in_stamp_order():
    corners = board_points(COLS, ROWS, SQUARE)[:, :2]
    stamps = [0.3, 0.0, 0.1, 0.6, 0.65, 1.2]
    kept = thin_views([View(s, corners, 1.0) for s in stamps], 0.5)
    assert [v.stamp for v in kept] == [0.0, 0.6, 1.2]
    assert thin_views([], 0.5) == []


def test_still_and_yaml():
    a = np.zeros((4, 2))
    assert is_still(a, a + 0.5, 1.0)
    assert not is_still(a, a + 2.0, 1.0)
    from lite3_perception.core.intrinsics import Calibration
    cal = Calibration('equidistant', np.array([[300.0, 0, 320], [0, 301, 240],
                                               [0, 0, 1]]),
                      np.array([0.1, 0.0, 0.0, 0.0]), 0.2, 0.3, 20)
    y = camera_info_yaml(cal, 640, 480, 'cam_left')
    assert y['distortion_model'] == 'equidistant'
    assert y['distortion_coefficients']['cols'] == 4
    assert y['camera_matrix']['data'][0] == 300.0
    assert len(y['projection_matrix']['data']) == 12
    # Round trip into the projection model.
    CameraModel.from_camera_info(640, 480, y['camera_matrix']['data'],
                                 y['distortion_coefficients']['data'],
                                 y['distortion_model'])
