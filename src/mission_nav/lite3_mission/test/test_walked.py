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
    assert lv.note(0.0, 0.0, 0.0, 0.02) is None
    assert lv.note(0.7, 0.0, 0.0, 0.03) == (0, 0)   # left the start cell
    assert lv.note(1.02, 0.0, 0.0, 0.05) is None
    assert not lv.level((2, 0))                     # not seen yet
    assert lv.note(1.6, 0.0, 0.0, 0.04) == (1, 0)
    assert lv.level((1, 0))


def _drive(lv, x0, x1, y, tile):
    """Walk along +x over a tile from tile[0] to tile[1] (flat on top)."""
    x = x0
    while x < x1:
        front, rear = x + 0.285, x - 0.285
        up = 0.45 if rear < tile[0] <= front else 0.07      # climbing on
        down = 0.45 if rear < tile[1] <= front else 0.02    # coming off
        lv.note(x, y, 0.0, up, down)
        x += 0.05


def test_run11_tile_is_not_level_and_the_cell_before_is():
    """Level through (1, 0); the tile fills (2, 0) (1.53 to 2.55 m)."""
    lv = LevelCrossings(PITCH, 0.35, 0.26)
    _drive(lv, 0.0, 3.6, -0.07, (1.53, 2.55))
    assert lv.level((0, 0))
    # The climb begins with the centre still in (1, 0): the front feet are
    # on the tile, so the tilt is the tile's.
    assert lv.level((1, 0))
    assert not lv.level((2, 0)) and lv.tilted((2, 0))
    assert lv.level((3, 0))


def test_run69_flat_topped_tile_is_not_level():
    """
    Level in the tile's middle, tilted only while climbing on and off.

    Run69, 2026-11-27: 16 to 20 degrees nose up entering (1, -1), 5 to 7
    degrees on top within 0.35 m of its centre; the cell was dropped as
    level and then entered in the ordinary gait.
    """
    lv = LevelCrossings(PITCH, 0.35, 0.26)
    yaw = -1.5708                               # walking towards -y
    for y, up in ((0.0, 0.03), (-0.2, 0.03), (-0.40, 0.28), (-0.53, 0.34),
                  (-0.62, 0.35), (-0.69, 0.10), (-0.72, 0.09),
                  (-1.02, 0.08)):
        lv.note(1.02, y, yaw, up)
    assert not lv.level((1, -1)) and lv.tilted((1, -1))
    assert lv.level((1, 0))
    # Turned round on top and walked back off, nose down: still the tile's.
    lv2 = LevelCrossings(PITCH, 0.35, 0.26)
    lv2.note(1.02, -1.02, 1.5708, 0.05, 0.05)
    lv2.note(1.02, -0.45, 1.5708, 0.0, 0.27)    # rear feet still on it
    assert lv2.tilted((1, -1)) and not lv2.tilted((1, 0))


def test_roll_is_the_centre_cell_s_and_no_middle_no_verdict():
    lv = LevelCrossings(PITCH, 0.35, 0.26)
    lv.note(0.55, 0.0, 0.0, 0.02, 0.02, 0.5)    # in (1, 0), by its side
    assert lv.tilted((1, 0)) and not lv.tilted((0, 0))
    lv = LevelCrossings(PITCH, 0.35, 0.26)
    lv.note(0.60, 0.0, 0.0, 0.02)               # 0.42 m from the centre
    assert not lv.level((1, 0))                 # middle never passed
    lv.note(1.0, 0.0, 0.0, 0.03)
    assert lv.level((1, 0))


def test_walked_add():
    w = WalkedCells(PITCH, 0.25)
    w.add((3, 1))
    assert (3, 1) in w
