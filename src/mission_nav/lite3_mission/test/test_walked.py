"""Cells walked in the ordinary gait are not terrain (run9, 2026-11-26)."""

from lite3_mission.core.walked import LevelCrossings, WalkedCells

PITCH = 1.02


def test_start_cell_is_walked_from_the_beginning():
    w = WalkedCells(PITCH, 0.25)
    assert (0, 0) in w
    assert (1, 0) not in w


def test_cell_walked_near_its_centre_in_the_ordinary_gait():
    w = WalkedCells(PITCH, 0.25)
    # Just over the cell side: in the cell, not near its centre.
    assert w.note(0.55, 0.0, True) is None
    assert (1, 0) not in w
    assert w.note(0.80, 0.05, True) == (1, 0)
    assert (1, 0) in w
    assert w.note(1.02, 0.0, True) is None          # reported once


def test_not_walked_while_a_behaviour_or_the_remote_drives():
    w = WalkedCells(PITCH, 0.25)
    assert w.note(1.02, 0.0, False) is None
    assert (1, 0) not in w


def test_run9_start_cell_hint_after_stepping_back():
    # The robot stood in (0, 0), stepped 0.55 m back and the terrain hint
    # for (0, 0) was taken: the start cell must stay exempt.
    w = WalkedCells(PITCH, 0.25)
    w.note(-0.55, -0.1, True)
    assert (0, 0) in w
    assert (-1, 0) not in w


def test_negative_cells_and_another_start():
    w = WalkedCells(PITCH, 0.25, start=(2, -1))
    assert (2, -1) in w and (0, 0) not in w
    assert w.note(-1.0, -2.05, True) == (-1, -2)


def test_cell_crossed_level_through_its_middle():
    lv = LevelCrossings(PITCH, 0.35, 0.26)
    assert lv.note(0.0, 0.0, 0.02) is None
    assert lv.note(0.7, 0.0, 0.03) == (0, 0)        # left the start cell
    assert lv.note(1.02, 0.0, 0.05) is None
    assert not lv.level((2, 0))                     # not seen yet
    assert lv.note(1.6, 0.0, 0.04) == (1, 0)
    assert lv.level((1, 0))


def test_run11_tile_is_not_level_and_the_cell_before_is():
    """Level through (1, 0); 0.4 to 0.5 rad over the whole of (2, 0)."""
    lv = LevelCrossings(PITCH, 0.35, 0.26)
    x = 0.0
    while x < 3.2:
        on_edge = 1.40 <= x < 1.75 or 2.45 <= x < 2.70
        lv.note(x, -0.07, 0.45 if on_edge else 0.07)
        x += 0.05
    assert lv.level((1, 0))         # the climb at 1.40-1.52 m is by its side
    assert not lv.level((2, 0))
    assert lv.level((0, 0))


def test_tilt_only_by_a_cell_s_side_does_not_count_and_no_middle_no_verdict():
    lv = LevelCrossings(PITCH, 0.35, 0.26)
    lv.note(0.55, 0.0, 0.5)         # in (1, 0), 0.47 m from its centre
    assert not lv.level((1, 0))     # middle never passed: no verdict
    lv.note(1.0, 0.0, 0.03)
    assert lv.level((1, 0))


def test_walked_add():
    w = WalkedCells(PITCH, 0.25)
    w.add((3, 1))
    assert (3, 1) in w
