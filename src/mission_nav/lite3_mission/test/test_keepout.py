"""Tests for core/keepout.py: lab keepout mask for Nav2's KeepoutFilter."""

import math

from lite3_mission.core.grid import Transform2D
from lite3_mission.core.keepout import (
    CLEAR, KEEPOUT, build_mask, cell_pairs)
import numpy as np
import pytest

PITCH = 1.02


def _value(mask, x, y):
    """Mask value at a map point, CLEAR outside the mask."""
    c = int(math.floor((x - mask.origin_x) / mask.resolution))
    r = int(math.floor((y - mask.origin_y) / mask.resolution))
    if not (0 <= r < mask.height and 0 <= c < mask.width):
        return CLEAR
    return mask.data[r * mask.width + c]


def test_cell_pairs():
    assert cell_pairs([0, 2, 1, -1]) == [(0, 2), (1, -1)]
    assert cell_pairs([]) == []
    with pytest.raises(ValueError):
        cell_pairs([0, 2, 1])


def test_empty_mask_is_clear():
    # Unknown (-1), not free (0): KeepoutFilter skips unknown mask cells but
    # would write 0 over unknown costmap cells (Humble keepout_filter.cpp).
    assert CLEAR == -1
    m = build_mask([], PITCH, 0.3, Transform2D(), 0.05)
    assert m.data == [CLEAR] and m.width == m.height == 1


def test_rotated_mask_has_no_free_pixels():
    tf = Transform2D(0.3, 0.2, math.radians(25))
    m = build_mask([(0, 2)], PITCH, 0.1, tf, 0.05)
    assert set(m.data) == {KEEPOUT, CLEAR}


def test_cell_with_margin_identity_frame():
    m = build_mask([(0, 2)], PITCH, 0.3, Transform2D(), 0.05)
    cx, cy = 0.0, 2 * PITCH
    assert _value(m, cx, cy) == KEEPOUT
    # Inside the margin past the cell side, and just beyond it.
    assert _value(m, cx, cy - 0.51 - 0.25) == KEEPOUT
    assert _value(m, cx, cy - 0.51 - 0.36) == CLEAR
    # Neighbouring cell centres stay clear (the goal points are there).
    assert _value(m, cx, cy - PITCH) == CLEAR
    assert _value(m, cx + PITCH, cy) == CLEAR
    assert len(m.data) == m.width * m.height


def test_rotated_and_shifted_arena():
    tf = Transform2D(1.5, -0.7, math.radians(30))
    m = build_mask([(0, 2)], PITCH, 0.3, tf, 0.05)
    cx, cy = tf.apply(0.0, 2 * PITCH)
    assert _value(m, float(cx), float(cy)) == KEEPOUT
    nx, ny = tf.apply(0.0, PITCH)
    assert _value(m, float(nx), float(ny)) == CLEAR
    # Corner of the grown square along the arena axes, not the map axes.
    kx, ky = tf.apply(0.75, 2 * PITCH + 0.75)
    assert _value(m, float(kx), float(ky)) == KEEPOUT
    fx, fy = tf.apply(0.9, 2 * PITCH)
    assert _value(m, float(fx), float(fy)) == CLEAR


def test_keepout_area_matches_grown_square():
    m = build_mask([(1, 1)], PITCH, 0.3, Transform2D(), 0.05)
    area = np.count_nonzero(np.array(m.data) == KEEPOUT) * 0.05 ** 2
    assert area == pytest.approx((PITCH + 0.6) ** 2, rel=0.08)


def test_footprint_carve_only_the_new_cell_under_the_robot():
    # Run2, 25 Nov: the terrain hint for (0, -1) came with the robot at the
    # boundary of (0, 0) and (0, -1), facing it; the keepout covered 3 cm of
    # the body.
    from lite3_mission.core.keepout import carve, cells_pixels, \
        footprint_pixels
    tf = Transform2D(0.0, 0.0, 0.0)
    mask = build_mask([(0, -1)], 1.02, 0.03, tf, 0.05)
    robot = Transform2D(0.0, -0.25, -math.pi / 2)   # nose 0.03 m past -0.51
    under = footprint_pixels(mask, robot, 0.285, 0.195, 0.05)
    new = cells_pixels(mask, [(0, -1)], 1.02, 0.03, tf)
    region = under & new
    assert region.any()
    carved = carve(mask, region)
    data = np.array(carved.data).reshape(carved.height, carved.width)
    assert not ((data == KEEPOUT) & under).any()
    # the rest of the cell stays keepout
    assert (data == KEEPOUT).sum() > 0.9 * (np.array(mask.data) == KEEPOUT).sum()
    # robot clear of the cell: nothing under it
    away = Transform2D(0.0, 0.3, 0.0)
    assert not (footprint_pixels(mask, away, 0.285, 0.195, 0.05) & new).any()
