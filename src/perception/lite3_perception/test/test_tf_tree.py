"""P2 task 7: static TF tree and overlay drawing."""

import math

import numpy as np
import pytest

from lite3_perception.core.overlay import draw_points
from lite3_perception.core.projection import apply, make_transform
from lite3_perception.core.tf_tree import StaticTree


def _yaw(deg, xyz):
    a = math.radians(deg) / 2
    return make_transform(xyz, [0.0, 0.0, math.sin(a), math.cos(a)])


def test_lookup_across_branches():
    tree = StaticTree()
    tree.add('base_link', 'livox_frame', _yaw(0, [0.2, 0.0, 0.1]))
    tree.add('base_link', 'cam_left', _yaw(90, [0.1, 0.1, 0.0]))
    t = tree.lookup('cam_left', 'livox_frame')
    # The Livox origin seen from the left camera (facing +y of base_link).
    p = apply(t, np.zeros((1, 3)))[0]
    assert p == pytest.approx([-0.1, -0.1, 0.1])
    assert tree.lookup('livox_frame', 'livox_frame') == pytest.approx(np.eye(4))
    assert np.allclose(tree.lookup('base_link', 'cam_left'),
                       _yaw(90, [0.1, 0.1, 0.0]))


def test_chain_and_unconnected_frames():
    tree = StaticTree()
    tree.add('base_link', 'camera_link', _yaw(0, [0.25, 0.0, 0.07]))
    tree.add('camera_link', 'camera_color_frame', _yaw(0, [0.0, 0.03, 0.0]))
    t = tree.lookup('base_link', 'camera_color_frame')
    assert t[:3, 3] == pytest.approx([0.25, 0.03, 0.07])
    tree.add('map', 'odom', np.eye(4))
    assert tree.lookup('base_link', 'odom') is None
    assert 'camera_color_frame' in tree.frames()


def test_draw_points_skips_outside_and_nan():
    img = np.zeros((10, 10, 3), np.uint8)
    uv = np.array([[2.0, 3.0], [20.0, 3.0], [np.nan, 1.0], [7.0, 7.0]])
    out = draw_points(img, uv, np.array([1.0, 1.0, 1.0, 5.0]), radius=0)
    assert out[3, 2].any() and out[7, 7].any()
    assert img.sum() == 0
    # Near points are red-ish, far ones blue-ish (BGR).
    assert out[3, 2][2] > out[3, 2][0] and out[7, 7][0] > out[7, 7][2]
