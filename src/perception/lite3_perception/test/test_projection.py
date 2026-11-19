"""P2 G1: camera models, transforms, floor rays and heights at range."""

import math

import numpy as np
import pytest

from lite3_perception.core.projection import (
    apply, apply_ray, CameraModel, CameraModelError, floor_hit,
    height_at_range, horizontal_distance, invert, make_transform, rpy_matrix)

K = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
# A wide camera, like the 110 deg side cameras at 1280 x 720.
K_WIDE = [450.0, 0.0, 640.0, 0.0, 450.0, 360.0, 0.0, 0.0, 1.0]

MODELS = {
    'pinhole': CameraModel.from_camera_info(640, 480, K, [], 'plumb_bob'),
    'plumb_bob': CameraModel.from_camera_info(
        640, 480, K, [-0.12, 0.05, 0.001, -0.0005, -0.01], 'plumb_bob'),
    'rational': CameraModel.from_camera_info(
        640, 480, K, [-0.1, 0.02, 0.0, 0.0, 0.0, 0.05, 0.01, 0.0],
        'rational_polynomial'),
    'fisheye': CameraModel.from_camera_info(
        1280, 720, K_WIDE, [0.05, -0.02, 0.004, -0.001], 'equidistant'),
}


def _grid(model, step=40, margin=20):
    us = np.arange(margin, model.width - margin, step, dtype=float)
    vs = np.arange(margin, model.height - margin, step, dtype=float)
    return np.array([(u, v) for v in vs for u in us])


@pytest.mark.parametrize('name', sorted(MODELS))
def test_pixel_ray_point_pixel_round_trip(name):
    model = MODELS[name]
    uv = _grid(model)
    rays = model.pixel_rays(uv)
    assert np.allclose(np.linalg.norm(rays, axis=1), 1.0)
    assert np.all(rays[:, 2] > 0)
    for depth in (0.5, 3.0):
        points = rays * (depth / rays[:, 2:3])
        back, in_front = model.project(points)
        assert in_front.all()
        assert np.max(np.abs(back - uv)) < 0.05, name


def test_pinhole_projection_known_answer():
    uv, in_front = MODELS['pinhole'].project(
        np.array([[0.0, 0.0, 2.0], [1.0, -0.5, 2.0]]))
    assert in_front.all()
    assert np.allclose(uv, [[320.0, 240.0], [570.0, 115.0]])


def test_points_behind_camera_are_masked():
    uv, in_front = MODELS['plumb_bob'].project(
        np.array([[0.0, 0.0, -1.0], [0.1, 0.0, 0.01], [0.0, 0.0, 1.0]]))
    assert in_front.tolist() == [False, False, True]
    assert np.isnan(uv[0]).all() and np.isnan(uv[1]).all()


def test_fisheye_sees_wide_angles():
    # 50 deg off axis, inside a 110 deg field of view.
    angle = math.radians(50)
    point = np.array([[math.sin(angle), 0.0, math.cos(angle)]])
    uv, in_front = MODELS['fisheye'].project(point)
    assert in_front.all()
    assert 640 < uv[0, 0] < 1280
    ray = MODELS['fisheye'].pixel_ray(*uv[0])
    assert np.allclose(ray, point[0], atol=1e-4)


@pytest.mark.parametrize('k, d, model', [
    ([0.0] * 9, [], 'plumb_bob'),
    (K, [], 'kannala'),
    (K, [0.1, 0.2], 'plumb_bob'),
    (K, [0.1, 0.2, 0.3], 'equidistant'),
])
def test_unusable_camera_info_rejected(k, d, model):
    with pytest.raises(CameraModelError):
        CameraModel.from_camera_info(640, 480, k, d, model)


def test_empty_distortion_model_means_plumb_bob():
    assert CameraModel.from_camera_info(
        640, 480, K, [], '').distortion_model == 'plumb_bob'


def test_transform_compose_invert_apply():
    t = make_transform([1.0, 2.0, 0.5],
                       [0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)])
    p = apply(t, np.array([[1.0, 0.0, 0.0]]))
    assert np.allclose(p, [[1.0, 3.0, 0.5]])
    assert np.allclose(invert(t) @ t, np.eye(4))
    assert np.allclose(apply(invert(t), p), [[1.0, 0.0, 0.0]])


def test_rpy_matches_quaternion():
    yaw = math.radians(30)
    q = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
    assert np.allclose(rpy_matrix(0.0, 0.0, yaw), make_transform([0, 0, 0], q)[:3, :3])
    pitch = math.radians(20)
    r = rpy_matrix(0.0, pitch, 0.0)
    # Positive pitch about +y turns +x towards -z (looking down).
    assert np.allclose(r @ [1.0, 0.0, 0.0], [math.cos(pitch), 0.0, -math.sin(pitch)])


def _camera_looking_down(height, pitch_deg):
    """Optical frame -> arena for a camera at (0, 0, height), facing +x."""
    # Optical axes in a forward-facing body: z forward, x right (-y), y down (-z).
    optical_to_body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0],
                                [0.0, -1.0, 0.0]])
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(0.0, math.radians(pitch_deg), 0.0) @ optical_to_body
    t[:3, 3] = [0.0, 0.0, height]
    return t


def test_floor_ray_from_image_centre():
    t = _camera_looking_down(0.4, 20.0)
    model = MODELS['pinhole']
    origin, direction = apply_ray(t, np.zeros(3), model.pixel_ray(320.0, 240.0))
    hit = floor_hit(origin, direction)
    assert hit is not None
    assert hit[2] == pytest.approx(0.0, abs=1e-9)
    assert hit[0] == pytest.approx(0.4 / math.tan(math.radians(20)), rel=1e-6)
    assert hit[1] == pytest.approx(0.0, abs=1e-6)


def test_floor_ray_upwards_or_parallel_misses():
    assert floor_hit(np.array([0, 0, 0.4]), np.array([1.0, 0, 0.1])) is None
    assert floor_hit(np.array([0, 0, 0.4]), np.array([1.0, 0, 0.0])) is None
    assert floor_hit(np.array([0, 0, -0.1]), np.array([1.0, 0, -0.5])) is None


def test_height_at_range():
    origin = np.array([0.0, 0.0, 0.4])
    up = np.array([math.cos(math.radians(10)), 0.0, math.sin(math.radians(10))])
    assert height_at_range(origin, up, 2.0) == pytest.approx(
        0.4 + 2.0 * math.tan(math.radians(10)))
    diagonal = np.array([1.0, 1.0, 0.0]) / math.sqrt(2)
    assert height_at_range(origin, diagonal, 3.0) == pytest.approx(0.4)
    assert height_at_range(origin, np.array([0.0, 0.0, 1.0]), 1.0) is None


def test_horizontal_distance_ignores_z():
    assert horizontal_distance(np.array([0, 0, 5.0]),
                               np.array([3.0, 4.0, -2.0])) == pytest.approx(5.0)


def test_floor_frame_keeps_yaw_and_drops_to_floor():
    from lite3_perception.core.projection import floor_frame
    yaw, pitch = math.radians(30), math.radians(3)
    base = np.eye(4)
    base[:3, :3] = rpy_matrix(math.radians(2), pitch, yaw)
    base[:3, 3] = [1.0, -2.0, 0.05]
    arena = floor_frame(base, 0.31)
    assert arena[:3, 3] == pytest.approx([1.0, -2.0, 0.05 - 0.31])
    assert arena[:3, :3] == pytest.approx(rpy_matrix(0.0, 0.0, yaw), abs=1e-3)
    assert (arena[:3, :3] @ [0.0, 0.0, 1.0]) == pytest.approx([0.0, 0.0, 1.0])
