"""Cells walked in the ordinary gait are not terrain (run9, 2026-11-26)."""

from lite3_mission.core.walked import WalkedCells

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
