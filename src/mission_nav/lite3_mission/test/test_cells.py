"""Tests for core/cells.py: indexing, goal points, coverage (P3 G1)."""

import math
import os

from arenas import arena_a, arena_b, render
from lite3_mission.core.cells import (
    CellBook, CellParams, cell_centre, cell_of, load_cell_pitch,
    side_between, side_cells, sides_of)
from lite3_mission.core.grid import GridThresholds, Transform2D, safe_mask
import pytest

PITCH = 1.02
PARAMS = CellParams(pitch=PITCH, inner_margin_m=0.1, min_free_frac=0.25,
                    reach_m=0.25, max_attempts=2)
TH = GridThresholds()
CLEARANCE = 0.22


def test_cell_of_rounds_to_nearest_centre():
    assert cell_of(0.0, 0.0, PITCH) == (0, 0)
    assert cell_of(0.50, -0.50, PITCH) == (0, 0)
    assert cell_of(0.52, -0.52, PITCH) == (1, -1)
    assert cell_of(2.04, 3.06, PITCH) == (2, 3)
    assert cell_of(-1.53, 0.0, PITCH) == (-1, 0)   # half rounds up


def test_cell_centre_inverse_of_cell_of():
    for idx in [(0, 0), (3, -2), (-4, 5)]:
        assert cell_of(*cell_centre(idx, PITCH), PITCH) == idx


def test_sides():
    assert side_between((1, 2), (2, 2)) == ('v', 1, 2)
    assert side_between((1, 3), (1, 2)) == ('h', 1, 2)
    with pytest.raises(ValueError):
        side_between((0, 0), (1, 1))
    for s in sides_of((4, -1)):
        assert (4, -1) in side_cells(s)


def test_load_cell_pitch(tmp_path):
    f = tmp_path / 'arena.yaml'
    f.write_text('cell_pitch_m: 1.02\n')
    assert load_cell_pitch(str(f)) == pytest.approx(1.02)
    f.write_text('cell_pitch_m: 0\n')
    with pytest.raises(ValueError):
        load_cell_pitch(str(f))


def test_shared_arena_yaml_pitch():
    path = os.path.join(os.path.dirname(__file__), '..', '..', '..',
                        'lite3_bringup', 'config', 'arena.yaml')
    if not os.path.isfile(path):
        pytest.skip('lite3_bringup arena.yaml not found next to the package')
    assert load_cell_pitch(path) == pytest.approx(PITCH)


def _book(spec, tf=Transform2D()):
    grid = render(spec, arena_in_world=tf)
    free = grid.free(TH)
    safe = safe_mask(grid, TH, CLEARANCE)
    book = CellBook(PARAMS)
    window = [(i, j) for i in range(-3, 7) for j in range(-3, 7)]
    book.update(grid, free, safe, tf, window)
    return book


@pytest.mark.parametrize('tf', [Transform2D(), Transform2D(1.3, -0.7, 0.6)])
def test_free_centres_and_blocked_centre(tf):
    spec = arena_a()
    book = _book(spec, tf)
    for idx in spec.cells:
        assert book.is_cell(idx), idx
        goal = book.goals[idx]
        if idx == (2, 1):
            assert goal is None          # prop leaves no room: not required
            assert idx not in book.uncovered()
            continue
        assert goal is not None, idx
        cx, cy = cell_centre(idx, PITCH)
        d = math.hypot(goal[0] - cx, goal[1] - cy)
        if idx in spec.props:
            # nearest free point: clear of the prop plus clearance, in cell
            assert d >= spec.props[idx] + CLEARANCE - 0.06
            assert d <= PITCH / 2
            assert cell_of(*goal, PITCH) == idx
        else:
            assert d < 0.01, (idx, goal)


def test_positions_outside_layout_are_still_free_lab_floor():
    # The fixture's lab floor is known free, so positions outside the layout
    # look like cells here; walls.py, not cells.py, keeps them out.
    book = _book(arena_b())
    assert book.is_cell((3, 3))


def test_unknown_positions_are_not_cells():
    spec = arena_a()
    grid = render(spec)
    grid.data[:] = -1
    book = CellBook(PARAMS)
    book.update(grid, grid.free(TH), safe_mask(grid, TH, CLEARANCE),
                Transform2D(), list(spec.cells))
    assert not any(book.is_cell(c) for c in spec.cells)
    assert book.uncovered() == []


def test_pass_by_pose_and_uncovered():
    spec = arena_a()
    book = _book(spec)
    before = set(book.uncovered())
    assert (0, 0) in before and (1, 0) in before
    assert book.observe_pose(0.2, 0.1) == [(0, 0)]       # 0.22 m from centre
    assert book.observe_pose(3.06, 0.3) == []            # 0.30 m: too far
    assert (0, 0) not in book.uncovered()
    assert book.observe_pose(0.0, 0.0) == []              # no double count


def test_blocked_after_attempts():
    book = _book(arena_a())
    assert not book.record_failure((1, 1))
    assert (1, 1) in book.uncovered()
    assert book.record_failure((1, 1))
    assert (1, 1) not in book.uncovered()
