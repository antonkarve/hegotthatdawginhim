"""Tests for core/frontiers.py (P3 G1)."""

import math

from lite3_mission.core.frontiers import (
    assign_goals, find_frontiers, frontier_mask)
from lite3_mission.core.grid import Grid, GridThresholds
import numpy as np

TH = GridThresholds()
RES = 0.05


def _grid(h=60, w=60, value=-1):
    return Grid(np.full((h, w), value, dtype=np.int8), RES, 0.0, 0.0)


def test_mask_is_free_next_to_unknown():
    g = _grid()
    g.data[20:40, 20:40] = 0
    m = frontier_mask(g, TH)
    assert m[20, 25] and m[39, 30] and m[30, 20]
    assert not m[30, 30]                      # interior free
    assert not m[10, 10]                      # unknown itself


def test_occupied_border_is_not_a_frontier():
    g = _grid()
    g.data[20:40, 20:40] = 0
    g.data[19, :] = 100                       # wall along the bottom edge
    g.data[20, :] = 100
    m = frontier_mask(g, TH)
    assert not m[20, 30]


def test_groups_and_min_size():
    g = _grid(value=100)
    g.data[10:50, 10:50] = 0                  # free room, walled
    g.data[10:50, 49] = -1                    # 2.0 m open edge to unknown
    g.data[30:33, 9] = -1                     # 3 px gap: 0.15 m
    fr = find_frontiers(g, TH, min_size_m=0.3)
    assert len(fr) == 1
    assert fr[0].size_m >= 1.9
    cx, cy = fr[0].centroid
    assert math.isclose(cx, 48.5 * RES, abs_tol=0.06)
    assert math.isclose(cy, 29.5 * RES, abs_tol=0.1)
    assert len(find_frontiers(g, TH, min_size_m=0.1)) == 2


def test_goal_is_reachable_pixel_near_centroid():
    g = _grid(value=100)
    g.data[10:50, 10:50] = 0
    g.data[10:50, 49] = -1
    fr = find_frontiers(g, TH, 0.3)
    reachable = np.zeros(g.shape, dtype=bool)
    reachable[10:50, 10:44] = True            # safe region stops short
    assign_goals(fr, g, reachable, search_radius_m=0.5)
    gx, gy = fr[0].goal
    row, col = g.to_pixel(gx, gy)
    assert reachable[row, col]
    assert math.hypot(gx - fr[0].centroid[0], gy - fr[0].centroid[1]) <= 0.5


def test_goal_none_when_nothing_reachable_nearby():
    g = _grid(value=100)
    g.data[10:50, 10:50] = 0
    g.data[10:50, 49] = -1
    fr = find_frontiers(g, TH, 0.3)
    reachable = np.zeros(g.shape, dtype=bool)
    reachable[10:20, 10:20] = True
    assign_goals(fr, g, reachable, search_radius_m=0.5)
    assert fr[0].goal is None
