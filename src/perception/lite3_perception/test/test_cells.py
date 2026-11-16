"""core/cells.py: arena.yaml loading and cell centres."""

import os

from ament_index_python.packages import get_package_share_directory
from lite3_perception.core.cells import (
    ArenaConfigError, cell_centre, load_cell_pitch)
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
