"""Gait choice with terrain cells driven through (core/terrain_gait.py)."""

import numpy as np

from lite3_mission.core.grid import Grid, GridThresholds, Transform2D
from lite3_mission.core.terrain_gait import (
    choose_gait, clear_of, distance_to_cell, GaitParams, GaitView, NORMAL,
    props_area_m2, TERRAIN, terrain_ahead, TiltTrack)

PITCH = 1.02
P = GaitParams(PITCH, ahead_m=0.8, clear_m=0.35, level_m=0.30,
               props_min_m2=0.01)
CELLS = frozenset({(2, 0)})


def _view(robot, in_terrain=False, ahead=None, up=False, climbed=False,
          level_m=0.0, props=0.0, cells=CELLS):
    return GaitView(in_terrain, robot, cells, ahead, up, climbed, level_m,
                    props)


def test_distance_and_clear():
    assert distance_to_cell(2.04, 0.2, (2, 0), PITCH) == 0.0
    assert abs(distance_to_cell(1.02, 0.0, (2, 0), PITCH) - 0.51) < 1e-9
    assert clear_of(1.02, 0.0, CELLS, PITCH, 0.35)
    assert not clear_of(1.30, 0.0, CELLS, PITCH, 0.35)
    assert clear_of(0.0, 0.0, [], PITCH, 0.35)


def test_ahead_on_a_straight_way_in():
    goal = [(2.04, 0.0)]
    # From the centre of the cell two before: the side is 1.53 m away.
    assert terrain_ahead(goal, (0.0, 0.0), CELLS, PITCH, 0.8) is None
    # 0.80 m before the side, inside the cell before.
    assert terrain_ahead(goal, (0.70, 0.0), CELLS, PITCH, 0.8) is None
    assert terrain_ahead(goal, (0.75, 0.0), CELLS, PITCH, 0.8) == (2, 0)
    assert terrain_ahead(goal, (1.02, 0.0), CELLS, PITCH, 0.8) == (2, 0)


def test_ahead_follows_the_plan_from_the_robot():
    # The plan turns away before the terrain cell: not ahead.
    plan = [(0.0, 0.0), (1.02, 0.0), (1.02, 1.02), (1.02, 2.04)]
    assert terrain_ahead(plan, (1.0, 0.0), CELLS, PITCH, 0.8) is None
    # The plan turns into it round a corner.
    plan = [(1.02, 1.02), (1.02, 0.0), (2.04, 0.0)]
    assert terrain_ahead(plan, (1.02, 0.9), CELLS, PITCH, 0.8) is None
    assert terrain_ahead(plan, (1.02, 0.2), CELLS, PITCH, 0.8) == (2, 0)
    # Points behind the robot do not count.
    plan = [(2.04, 0.0), (3.06, 0.0), (4.08, 0.0)]
    assert terrain_ahead(plan, (3.2, 0.0), CELLS, PITCH, 0.8) is None
    assert terrain_ahead([], (0.0, 0.0), CELLS, PITCH, 0.8) is None
    assert terrain_ahead(plan, (0.0, 0.0), [], PITCH, 0.8) is None


def test_terrain_gait_in_and_before_a_terrain_cell():
    assert choose_gait(P, _view((0.0, 0.0)))[0] == NORMAL
    assert choose_gait(P, _view((1.0, 0.0), ahead=(2, 0)))[0] == TERRAIN
    assert choose_gait(P, _view((2.0, 0.1)))[0] == TERRAIN
    # A goal in the terrain cell's centre: reached in the terrain gait.
    assert choose_gait(P, _view((2.04, 0.0), in_terrain=True))[0] == TERRAIN


def test_back_to_the_ordinary_gait_only_when_down_and_clear():
    def back(**kw):
        return choose_gait(P, _view(in_terrain=True, **kw))

    # Just past the side: the body is still over the tile.
    assert back(robot=(2.75, 0.0), climbed=True, level_m=1.0)[0] == TERRAIN
    # Clear, but it has climbed and not come down (the tile is longer
    # than the cell reported, run11).
    assert back(robot=(3.06, 0.0), up=True, climbed=True)[0] == TERRAIN
    # Down, but only just.
    assert back(robot=(3.06, 0.0), climbed=True, level_m=0.1)[0] == TERRAIN
    assert back(robot=(3.06, 0.0), climbed=True, level_m=0.3)[0] == NORMAL
    # A cell reported as terrain that was flat: nothing to come down from.
    assert back(robot=(3.06, 0.0))[0] == NORMAL
    # The way leads back onto terrain.
    assert back(robot=(3.06, 0.0), ahead=(2, 0), climbed=True,
                level_m=1.0)[0] == TERRAIN


def test_props_in_the_cell_keep_the_terrain_gait():
    gait, why = choose_gait(P, _view((3.06, 0.0), in_terrain=True,
                                     climbed=True, level_m=1.0, props=0.02))
    assert gait == TERRAIN and 'props' in why
    # In the ordinary gait props change nothing.
    assert choose_gait(P, _view((3.06, 0.0), props=0.5))[0] == NORMAL


def test_tilt_track_counts_the_climb_and_the_descent():
    t = TiltTrack(0.26, 0.17, 1.0)
    x = 0.0

    def walk(dist, tilt):
        nonlocal x
        for _ in range(int(round(dist / 0.02))):
            x += 0.02
            t.note(x, 0.0, tilt)

    walk(0.5, 0.05)
    assert not t.up and t.episodes == 0
    walk(0.1, 0.45)                 # front legs up the edge
    assert t.up and t.tilted
    walk(0.5, 0.08)                 # on top: level, but up
    assert t.up and t.episodes == 1
    walk(0.1, 0.20)                 # between the thresholds: no change
    assert t.episodes == 1
    walk(0.1, 0.50)                 # down the far edge
    walk(0.1, 0.05)
    assert not t.up and t.episodes == 2
    assert 0.05 < t.level_m < 0.15
    walk(0.3, 0.05)
    assert t.level_m >= 0.3


def test_tilt_track_long_level_walk_is_floor():
    t = TiltTrack(0.26, 0.17, 1.0)
    t.note(0.0, 0.0, 0.5)           # a stumble: one episode, "up"
    t.note(0.0, 0.0, 0.0)
    assert t.up
    for k in range(1, 60):
        t.note(0.02 * k, 0.0, 0.03)
    assert not t.up and t.episodes == 0
    # Standing still does not count as a level walk.
    t.note(2.0, 0.0, 0.5)
    t.note(2.0, 0.0, 0.0)
    for _ in range(100):
        t.note(2.0, 0.0, 0.0)
    assert t.up


def test_props_area():
    res = 0.05
    data = np.zeros((80, 80), dtype=np.int8)
    grid = Grid(data, res, -1.0, -1.0)
    th = GridThresholds()
    tf = Transform2D()
    # Walls on the sides of cell (1, 0) (x 0.51..1.53, y -0.51..0.51).
    data[:, 30] = 100               # x = 0.50..0.55
    data[9, :] = 100                # y = -0.55..-0.50
    assert props_area_m2(grid, th, tf, (1, 0), PITCH, 0.20) == 0.0
    # A box 0.15 x 0.15 m in the middle.
    data[19:22, 39:42] = 100
    area = props_area_m2(grid, th, tf, (1, 0), PITCH, 0.20)
    assert abs(area - 9 * res * res) < 1e-9
    assert props_area_m2(grid, th, tf, (0, 0), PITCH, 0.20) == 0.0
    # The arena turned in the map: the same box is found.
    turned = Transform2D(0.0, 0.0, np.pi / 2)
    assert props_area_m2(grid, th, turned, (0, -1), PITCH, 0.20) > 0.0
