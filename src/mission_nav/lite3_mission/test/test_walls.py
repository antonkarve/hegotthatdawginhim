"""Tests for core/walls.py: side states and outer-opening detection (G1)."""

from dataclasses import replace
import math

from arenas import (
    ArenaSpec, arena_a, arena_b, arena_c, arena_v63, hide, hide_side, rect,
    render)
from lite3_mission.core.cells import CellParams, free_fraction
from lite3_mission.core.grid import Grid, GridThresholds, Transform2D
from lite3_mission.core.walls import (
    OPEN, UNKNOWN, WALL, WallParams, analyse, block_candidates,
    possible_final_sides, read_sides, window_positions)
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
# heading need not point at it, and the missing wall may be any of the final
# cell's three outer sides. ('h', 5, 1) looks along the block's outer wall:
# the opening rule misses it (the positions beyond have a wall), the shape
# rule does not.
V63_OPENINGS = [('v', 5, 2), ('h', 5, 2), ('h', 5, 1)]
YAWS = [0.0, math.pi / 2, math.pi, -math.pi / 2]
WP16 = replace(WP, max_arena_cells=16)
WPB = replace(WP16, block_short_cells=3, block_long_cells=5,
              block_max_unknown=3)


def _v63(opening, yaw, wp, grid_fn=None):
    spec = arena_v63(opening)
    # The arena frame turned about the start: cells keep their layout, the
    # robot's forward direction (+i) points another way in the world.
    tf = Transform2D(0.3, -0.2, yaw)
    grid = render(spec, arena_in_world=tf)
    if grid_fn is not None:
        grid = grid_fn(grid, spec, tf)
    states = read_sides(grid, TH, tf, wp)
    free = grid.free(TH)
    observed = {c for c in window_positions((0, 0), wp.window_cells + 1)
                if free_fraction(grid, free, tf, c, CP) >= CP.min_free_frac}
    return analyse(states, observed, wp), spec


@pytest.mark.parametrize('opening', V63_OPENINGS[:2])
@pytest.mark.parametrize('yaw', YAWS)
def test_opening_rule_finds_the_final_cell_outside_the_block(opening, yaw):
    model, _ = _v63(opening, yaw, WP16)
    assert model.opening == opening
    assert model.final_cell == (5, 2)
    assert len(model.arena) == 16
    assert model.block is None                  # shape not configured


@pytest.mark.parametrize('opening', V63_OPENINGS)
@pytest.mark.parametrize('yaw', YAWS)
def test_shape_rule_finds_the_final_cell_whichever_wall_is_missing(
        opening, yaw):
    model, spec = _v63(opening, yaw, WPB)
    assert model.final_cell == (5, 2)
    assert model.door == ('v', 4, 2)
    assert model.block == set(spec.cells) - {(5, 2)}
    assert model.arena == set(spec.cells)
    # The robot is kept in: the final cell's other sides are excluded.
    for side in [('v', 5, 2), ('h', 5, 2), ('h', 5, 1)]:
        assert side in model.exclusions()
    assert model.door not in model.exclusions()


def test_shape_rule_waits_while_too_much_of_the_boundary_is_unknown():
    def hide_far_end(grid, spec, tf):
        return hide_side(hide_side(hide_side(hide_side(
            grid, spec, ('v', 4, 0), tf), spec, ('v', 4, 1), tf),
            spec, ('h', 4, 2), tf), spec, ('h', 3, 2), tf)
    model, _ = _v63(('h', 5, 1), 0.0, WPB, hide_far_end)
    assert model.block is None and model.door is None


@pytest.mark.parametrize('spec_fn', [arena_a, arena_b, arena_c])
def test_shape_rule_is_silent_on_other_arenas(spec_fn):
    spec = spec_fn()
    grid = render(spec)
    states = read_sides(grid, TH, Transform2D(), WPB)
    free = grid.free(TH)
    observed = {c for c in window_positions((0, 0), WPB.window_cells + 1)
                if free_fraction(grid, free, Transform2D(), c, CP)
                >= CP.min_free_frac}
    model = analyse(states, observed, WPB)
    assert model.block is None
    assert model.final_cell == spec.final_cell()    # the opening rule still


def test_pocket_by_the_start_is_not_the_arena_while_the_block_is_possible():
    # Competition simulation, 2026-11-26, early view: the start cell's
    # prior walls and the wall ahead of (1, 0) close (0, 0) and (1, 0); the
    # doorway of (1, 0) onto the open floor of (1, 1) looks like an opening.
    states = {('v', -1, 0): WALL, ('h', 0, -1): WALL, ('h', 0, 0): WALL,
              ('v', 0, 0): OPEN, ('v', 1, 0): WALL, ('h', 1, -1): WALL,
              ('h', 1, 0): OPEN, ('h', 1, 1): OPEN, ('v', 0, 1): OPEN,
              ('v', 1, 1): OPEN, ('v', 0, 2): OPEN, ('v', 1, 2): OPEN}
    observed = {(0, 0), (1, 0), (1, 1), (1, 2)}
    old = analyse(states, observed, WP16)           # shape not configured
    assert old.opening == ('h', 1, 0) and len(old.arena) == 2
    model = analyse(states, observed, WPB)
    assert model.opening is None and model.final_cell is None


def test_block_candidates_cover_both_orientations():
    blocks = block_candidates((0, 0), 3, 5)
    assert len(blocks) == 30
    assert all(len(b) == 15 and (0, 0) in b for b in blocks)


def test_open_area_inside_the_arena_is_not_kept_as_an_opening():
    # (1, 1) and (2, 1) of arena_v63 have no wall at all, so the doorways of
    # the dead-end cells (0, 1) and (3, 1) look like openings onto open
    # floor. With the shape known they cannot be the final cell's missing
    # wall, and are not excluded.
    without, _ = _v63(('v', 5, 2), 0.0, WP16)
    assert ('v', 0, 1) in without.exclusions()
    assert ('v', 2, 1) in without.exclusions()
    model, _ = _v63(('v', 5, 2), 0.0, WPB)
    assert ('v', 0, 1) not in model.exclusions()
    assert ('v', 2, 1) not in model.exclusions()
    assert ('v', 5, 2) in model.exclusions()        # the real one stays


def test_suspicions_kept_when_the_arena_is_not_the_configured_shape():
    spec = arena_a()                                # 4 x 3: no 3 x 5 block
    grid = render(spec)
    states = read_sides(grid, TH, Transform2D(), WPB)
    assert possible_final_sides(states, (0, 0), WPB, set()) is None
    free = grid.free(TH)
    observed = {c for c in window_positions((0, 0), WPB.window_cells + 1)
                if free_fraction(grid, free, Transform2D(), c, CP)
                >= CP.min_free_frac}
    assert spec.opening in analyse(states, observed, WPB).exclusions()


def test_everything_stays_suspect_before_anything_is_known():
    assert possible_final_sides({}, (0, 0), WPB, set())     # not None, not empty
