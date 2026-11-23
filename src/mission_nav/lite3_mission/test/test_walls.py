"""Tests for core/walls.py: side states and outer-opening detection (G1)."""

from dataclasses import replace
import math

from arenas import (
    ArenaSpec, arena_a, arena_b, arena_c, arena_v63, hide, hide_side, rect,
    render)
from lite3_mission.core.cells import CellParams, free_fraction
from lite3_mission.core.grid import Grid, GridThresholds, Transform2D
from lite3_mission.core.walls import (
    OPEN, UNKNOWN, WALL, WallParams, analyse, read_sides, window_positions)
import numpy as np
import pytest

PITCH = 1.02
TH = GridThresholds()
WP = WallParams(pitch=PITCH, band_m=0.15, end_margin_m=0.1,
                wall_min_frac=0.4, open_min_frac=0.6, window_cells=8,
                clear_depth_cells=2, max_arena_cells=30)
CP = CellParams(pitch=PITCH, inner_margin_m=0.1, min_free_frac=0.25,
                reach_m=0.25, max_attempts=2)


def _model(spec, tf=Transform2D(), grid=None):
    grid = grid if grid is not None else render(spec, arena_in_world=tf)
    states = read_sides(grid, TH, tf, WP)
    free = grid.free(TH)
    observed = {c for c in window_positions((0, 0), WP.window_cells + 1)
                if free_fraction(grid, free, tf, c, CP) >= CP.min_free_frac}
    return analyse(states, observed, WP), states


def test_side_states_match_layout():
    spec = arena_a()
    _, states = _model(spec)
    for s in spec.walls():
        assert states[s] == WALL, s
    assert states[spec.opening] == OPEN
    assert states[('v', 1, 0)] == OPEN          # interior, no wall
    assert states[('h', 1, 1)] == WALL          # outer wall, top of (1, 1)


@pytest.mark.parametrize('spec_fn', [arena_a, arena_b, arena_c])
@pytest.mark.parametrize('tf', [Transform2D(), Transform2D(0.7, -1.1, 0.4)])
def test_opening_found_with_arena_and_final_cell(spec_fn, tf):
    spec = spec_fn()
    model, _ = _model(spec, tf)
    assert model.opening == spec.opening
    assert model.final_cell == spec.final_cell()
    assert model.arena == set(spec.cells)
    assert spec.opening in model.exclusions()


def test_unknown_outer_wall_blocks_confirmation_but_still_excluded():
    spec = arena_a()
    grid = hide_side(render(spec), spec, ('h', 0, 1))   # top wall of (0, 1)
    model, states = _model(spec, grid=grid)
    assert states[('h', 0, 1)] == UNKNOWN
    assert model.opening is None
    assert model.final_cell is None
    assert spec.opening in model.suspected
    assert spec.opening in model.exclusions()


def test_open_hall_interior_not_suspected():
    spec = ArenaSpec(cells=rect(4, 4, 0, -1), opening=('v', 3, 0))
    model, _ = _model(spec)
    inside = [s for s in model.suspected
              if all(c in spec.cells for c in
                     [(s[1], s[2]), (s[1] + (s[0] == 'v'),
                                     s[2] + (s[0] == 'h'))])]
    assert inside == []
    assert model.opening == spec.opening
    assert model.final_cell == (3, 0)


def test_missing_position_on_edge_not_mistaken():
    spec = arena_c()                                  # notch at (2, 1)
    model, _ = _model(spec)
    assert (2, 1) not in model.arena
    assert model.opening == spec.opening


def test_no_opening_when_arena_fully_closed():
    spec = arena_a()
    closed = ArenaSpec(cells=spec.cells, opening=('v', 99, 99),
                       interior_walls=spec.interior_walls)
    model, _ = _model(closed)
    assert model.opening is None


def test_lab_floor_seen_only_through_the_opening():
    # Outside the arena the map is unknown except a strip 2.5 cells deep
    # straight out of the opening, as the lidar sees it through the gap.
    spec = arena_a()                                  # opening east of (3, 1)
    grid = render(spec)
    rows, cols = np.mgrid[0:grid.shape[0], 0:grid.shape[1]]
    x, y = grid.to_world(rows, cols)
    inside = (x <= 3.6) & (x >= -0.6) & (y >= -1.6) & (y <= 1.6)
    strip = (x > 3.4) & (x < 3.6 + 2.5 * PITCH) & (np.abs(y - PITCH) < 0.5)
    model, _ = _model(spec, grid=hide(grid, inside | strip))
    assert model.opening == spec.opening
    assert model.final_cell == (3, 1)
    assert model.arena == set(spec.cells)


def test_side_inside_final_cell_not_suspected():
    # (1, 0) in arena_c is the final cell: its north side has open lab floor
    # two positions beyond it (through the opening), but no wall continues
    # from its west end post, so it is not an opening.
    spec = arena_c()
    model, _ = _model(spec)
    assert ('h', 1, 0) not in model.suspected
    assert spec.opening in model.suspected


def test_wall_at_the_map_edge_still_reads_as_wall():
    # arena_c's opening is at the bottom, so nothing is seen beyond its top
    # wall and the SLAM map ends there without the wall's own pixels (seen
    # in the P3 simulation). Crop the map the same way.
    spec = arena_c()
    grid = render(spec)
    top_y = 2.5 * PITCH                    # top outer wall line
    row = int((top_y - 0.1 - grid.origin_y) / grid.resolution)
    cropped = Grid(grid.data[:row].copy(), grid.resolution, grid.origin_x,
                   grid.origin_y)
    # Only walls crossing the edge (vertical ones) remain on the last row.
    assert cropped.occupied(TH)[-1, :].mean() < 0.1
    model, states = _model(spec, grid=cropped)
    for i in range(-2, 3):
        assert states[('h', i, 2)] == WALL, i
    assert model.opening == spec.opening
    assert model.final_cell == spec.final_cell()


# Booklet v6.3: 3 x 5 cells plus the final cell outside the block; the start
# heading need not point at it. The missing wall is the final cell's far
# side or its side away from the block. Its third outer side, which looks
# along the block's outer wall (('h', 5, 1) here), is not detected: the
# positions beyond it have a wall, so it is not taken for an opening (known
# limit, history 2026-11-23).
@pytest.mark.parametrize('opening', [('v', 5, 2), ('h', 5, 2)])
@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, math.pi, -math.pi / 2])
def test_final_cell_outside_the_block_is_found(opening, yaw):
    spec = arena_v63(opening)
    # The arena frame turned about the start: cells keep their layout, the
    # robot's forward direction (+i) points another way in the world.
    tf = Transform2D(0.3, -0.2, yaw)
    wp = replace(WP, max_arena_cells=16)
    grid = render(spec, arena_in_world=tf)
    states = read_sides(grid, TH, tf, wp)
    free = grid.free(TH)
    observed = {c for c in window_positions((0, 0), wp.window_cells + 1)
                if free_fraction(grid, free, tf, c, CP) >= CP.min_free_frac}
    model = analyse(states, observed, wp)
    assert model.opening == opening
    assert model.final_cell == (5, 2)
    assert len(model.arena) == 16
