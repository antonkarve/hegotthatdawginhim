"""core/cells.py: arena.yaml, cell centres and P2 G2 cell assignment."""

import os

from ament_index_python.packages import get_package_share_directory
from lite3_perception.core.cells import (
    ArenaConfigError, cell_centre, curtain_pair, load_cell_pitch, margin_bias,
    point_target_cell, snap, stairs_cell, terrain_cell)
import pytest


def test_shared_arena_yaml_loads():
    """The installed lite3_bringup arena.yaml gives the booklet pitch."""
    path = os.path.join(get_package_share_directory('lite3_bringup'),
                        'config', 'arena.yaml')
    assert load_cell_pitch(path) == pytest.approx(1.02)


@pytest.mark.parametrize('cell, expected', [
    ((0, 0), (0.0, 0.0)),
    ((1, 0), (1.02, 0.0)),
    ((-2, 3), (-2.04, 3.06)),
])
def test_cell_centre(cell, expected):
    """Cell centres are integer multiples of the pitch."""
    assert cell_centre(*cell, 1.02) == pytest.approx(expected)


@pytest.mark.parametrize('content', [
    'cell_pitch_m: 0\n',
    'cell_pitch_m: -1.02\n',
    'cell_pitch_m: "1.02"\n',
    'cell_pitch_m: true\n',
    'cell_pitch_m: .nan\n',
    'other: 1\n',
    '[1.02]\n',
    'cell_pitch_m: [unclosed\n',
], ids=['zero', 'negative', 'string', 'bool', 'nan', 'missing', 'list',
        'bad-yaml'])
def test_invalid_arena_rejected(tmp_path, content):
    """Malformed files and invalid pitches raise ArenaConfigError."""
    path = tmp_path / 'arena.yaml'
    path.write_text(content)
    with pytest.raises(ArenaConfigError):
        load_cell_pitch(str(path))


def test_missing_file_rejected(tmp_path):
    """A missing file raises ArenaConfigError, not OSError."""
    with pytest.raises(ArenaConfigError):
        load_cell_pitch(str(tmp_path / 'absent.yaml'))


PITCH = 1.02
THRESHOLD = 0.15
BIAS = 0.3
CORNER = 0.15


@pytest.mark.parametrize('point, cell', [
    ((0.0, 0.0), (0, 0)),
    ((0.5, -0.5), (0, 0)),
    ((0.52, 0.0), (1, 0)),
    ((-0.52, 0.0), (-1, 0)),
    ((2.05, -3.0), (2, -3)),
    ((0.51, 0.51), (1, 1)),
])
def test_snap(point, cell):
    """Points snap to the nearest cell centre; a boundary goes up."""
    assert snap(point, PITCH) == cell


def test_wall_point_ends_near_correct_centre():
    """A wall point 0.51 m from the centre ends 0.21 m from it (spec 8.1)."""
    biased = margin_bias((0.51, 0.0), (0.0, 0.0), PITCH, THRESHOLD, BIAS)
    assert biased == pytest.approx((0.21, 0.0))
    assert point_target_cell((0.51, 0.0), (0.0, 0.0), PITCH, THRESHOLD,
                             BIAS) == (0, 0)


@pytest.mark.parametrize('point, camera, cell', [
    # x axis, both sides of the boundary at x = 0.51.
    ((0.55, 0.0), (0.0, 0.0), (0, 0)),
    ((0.47, 0.0), (1.02, 0.0), (1, 0)),
    # y axis, both sides of the boundary at y = -0.51.
    ((0.0, -0.55), (0.0, 0.0), (0, 0)),
    ((0.0, -0.47), (0.0, -1.02), (0, -1)),
    # Both axes near a boundary at once.
    ((0.55, 0.55), (0.0, 0.0), (0, 0)),
    ((0.47, 0.47), (1.02, 1.02), (1, 1)),
])
def test_margin_bias_both_axes_both_sides(point, camera, cell):
    """A print on a boundary goes to the camera's side, on each axis."""
    assert point_target_cell(point, camera, PITCH, THRESHOLD, BIAS) == cell


def test_no_bias_away_from_boundaries():
    """Points well inside a cell are not moved."""
    assert margin_bias((0.2, -0.3), (5.0, 5.0), PITCH, THRESHOLD,
                       BIAS) == pytest.approx((0.2, -0.3))


def test_bias_never_passes_the_camera():
    """With the camera closer than bias_m, the point stops at the camera."""
    assert margin_bias((0.5, 0.0), (0.4, 0.0), PITCH, THRESHOLD,
                       BIAS) == pytest.approx((0.4, 0.0))
    assert margin_bias((0.5, 0.0), (0.5, 0.0), PITCH, THRESHOLD,
                       BIAS) == pytest.approx((0.5, 0.0))


def test_stairs_and_terrain_snap_without_bias():
    """Stairs and terrain cells are plain snaps (spec 8.3, 8.4)."""
    assert stairs_cell((1.4, 0.1), PITCH) == (1, 0)
    assert terrain_cell((-0.6, 2.0), PITCH) == (-1, 2)


@pytest.mark.parametrize('point, camera, near, far, midpoint', [
    # Vertical boundary x = 0.51, seen from each side.
    ((0.5, 0.1), (0.0, 0.0), (0, 0), (1, 0), (0.51, 0.0)),
    ((0.52, 0.1), (1.5, 0.0), (1, 0), (0, 0), (0.51, 0.0)),
    # Horizontal boundary y = -0.51, seen from each side.
    ((2.0, -0.5), (2.0, 0.0), (2, 0), (2, -1), (2.04, -0.51)),
    ((2.0, -0.52), (2.0, -1.2), (2, -1), (2, 0), (2.04, -0.51)),
])
def test_curtain_pairs_all_four_sides(point, camera, near, far, midpoint):
    """Near is the camera's side; near and far differ by 1 in one index."""
    pair = curtain_pair(point, camera, PITCH, CORNER)
    assert (pair.near, pair.far) == (near, far)
    assert pair.midpoint == pytest.approx(midpoint)
    assert sum(abs(a - b) for a, b in zip(pair.near, pair.far)) == 1


@pytest.mark.parametrize('camera, near, far', [
    # Mostly looking along +x: the vertical boundary x = 0.51.
    ((-1.0, 0.3), (0, 1), (1, 1)),
    # Mostly looking along +y: the horizontal boundary y = 0.51.
    ((0.3, -1.0), (1, 0), (1, 1)),
])
def test_curtain_corner_ambiguity(camera, near, far):
    """Near a corner the boundary the camera looks across wins."""
    pair = curtain_pair((0.58, 0.55), camera, PITCH, CORNER)
    assert (pair.near, pair.far) == (near, far)


def test_curtain_away_from_corner_takes_nearest_boundary():
    """Outside the corner zone the nearer boundary is used."""
    pair = curtain_pair((0.53, 0.2), (0.3, -2.0), PITCH, CORNER)
    assert (pair.near, pair.far) == ((0, 0), (1, 0))


def test_boundary_pair_forced_axis():
    from lite3_perception.core.cells import boundary_pair
    p = boundary_pair((6.0, 1.18), (5.0, 1.2), 1.02, True)
    assert (p.near, p.far) == ((5, 1), (6, 1))
    assert p.midpoint == pytest.approx((5.61, 1.02))
    q = boundary_pair((6.0, 1.18), (6.0, 0.2), 1.02, False)
    assert (q.near, q.far) == ((6, 1), (6, 2))
    assert q.midpoint == pytest.approx((6.12, 1.53))
