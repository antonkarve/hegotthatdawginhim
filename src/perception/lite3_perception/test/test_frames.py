"""P4: mosaics (core/frames.py); StampBuffer is covered by the qr_reader tests."""

import math

from lite3_perception.core.frames import (
    blind_point, mosaic, point_in_view, tilt_deg)
import numpy as np
import pytest


def _views(*shapes):
    return [(f'c{i}', np.full(s, 100 + i, np.uint8))
            for i, s in enumerate(shapes)]


@pytest.mark.parametrize('shapes', [
    [(720, 1280, 3)],
    [(720, 1280, 3), (480, 640, 3)],
    [(720, 1280, 3), (480, 640, 3), (720, 1280, 3)],
    [(2000, 3000, 3)] * 4,
    [(480, 640)],                                   # grey is accepted
])
@pytest.mark.parametrize('layout', ['grid', 'per_camera'])
def test_mosaic_within_limit_keeps_every_view(shapes, layout):
    out = mosaic(_views(*shapes), layout)
    assert sum(len(names) for names, _ in out) == len(shapes)
    for names, img in out:
        assert img.shape[1] <= 1024 and img.shape[0] <= 768
        assert img.ndim == 3
    if layout == 'grid':
        assert len(out) == 1
        assert out[0][0] == [f'c{i}' for i in range(len(shapes))]
    else:
        assert len(out) == len(shapes)


def test_mosaic_keeps_aspect_and_order():
    side, front = (720, 1280, 3), (480, 640, 3)
    (names, img), = mosaic(_views(side, front, side), 'grid')
    assert names == ['c0', 'c1', 'c2']
    # 2 x 2 grid: c0 top left, c1 top right, c2 bottom left.
    assert img[100, 100].tolist() == [100] * 3
    assert img[100, 1024 - 150].tolist() == [101] * 3
    assert img[768 - 100, 100].tolist() == [102] * 3


def test_small_view_not_upscaled():
    (names, img), = mosaic(_views((100, 200, 3)), 'grid')
    assert img.shape == (100, 200, 3)


def test_unknown_layout_and_empty():
    assert mosaic([], 'grid') == []
    with pytest.raises(ValueError):
        mosaic(_views((10, 10, 3)), 'collage')


def test_blind_point_on_the_cell_boundary():
    x, y, z = blind_point(1.02, -0.1, 0.3, -math.pi / 2, (1, 0), 1.02)
    assert (x, y, z) == pytest.approx((1.02, -0.51, 0.3))


def test_point_in_view_by_half_hfov():
    assert point_in_view(0.0, 0.0, 0.0, 90.0, 1.0, 0.99)       # 44.7 deg
    assert not point_in_view(0.0, 0.0, 0.0, 90.0, 1.0, 1.01)
    assert point_in_view(0.0, 0.0, math.pi, 60.0, -1.0, 0.1)   # wraps
    assert not point_in_view(0.0, 0.0, 0.0, 60.0, -1.0, 0.0)   # behind
    assert point_in_view(0.0, 0.0, 0.0, 10.0, 0.0, 0.0)        # at the camera


def test_ray_cell_exit_from_inside_and_from_a_neighbour():
    """Inside: as cell_exit_distance; outside: the far edge, or 0."""
    import math
    from lite3_perception.core.frames import cell_exit_distance, ray_cell_exit
    p = 1.02
    for x, y, yaw in ((0.0, 0.0, 0.0), (0.2, -0.1, 2.0), (0.4, 0.4, -1.0)):
        assert math.isclose(ray_cell_exit(x, y, yaw, (0, 0), p),
                            cell_exit_distance(x, y, yaw, (0, 0), p))
    assert math.isclose(ray_cell_exit(0.0, 0.3, math.pi / 2, (0, 1), p),
                        1.53 - 0.3)
    assert ray_cell_exit(0.0, 0.3, -math.pi / 2, (0, 1), p) == 0.0
    assert ray_cell_exit(0.0, 0.3, 0.0, (0, 1), p) == 0.0


@pytest.mark.parametrize('roll, pitch, want', [
    (0, 0, 0.0), (0, 29.4, 29.4), (5, 0, 5.0), (0, -13.1, 13.1)])
def test_tilt_deg(roll, pitch, want):
    from scipy.spatial.transform import Rotation
    q = Rotation.from_euler('xyz', [roll, pitch, 40], degrees=True).as_quat()
    assert tilt_deg(*q) == pytest.approx(want, abs=1e-6)
