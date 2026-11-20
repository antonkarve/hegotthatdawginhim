"""Tests for core/overlay.py."""

import numpy as np

from lite3_perception.core.overlay import draw_points


def test_draws_inside_points_only():
    img = np.zeros((20, 30, 3), np.uint8)
    uv = np.array([[5.0, 5.0], [100.0, 5.0], [np.nan, 1.0]])
    out = draw_points(img, uv, np.array([1.0, 1.0, 1.0]), radius=1)
    assert out[5, 5].any()
    assert not img.any()


def test_no_points_in_image_returns_copy():
    img = np.full((20, 30, 3), 7, np.uint8)
    for uv in (np.zeros((0, 2)), np.array([[-5.0, -5.0]])):
        out = draw_points(img, uv, np.ones(len(uv)))
        assert (out == img).all()
        assert out is not img
