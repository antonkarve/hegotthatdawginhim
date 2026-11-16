"""
Arena cell grid (docs/SPEC.md section 6.2; SPEC_PERCEPTION.md section 8).

ROS-free. Cell (i, j) has its centre at (i * pitch, j * pitch) in the arena
frame. Margin bias, snapping and curtain boundaries are added in P2.
"""

import math
from typing import Tuple

import yaml


class ArenaConfigError(ValueError):
    """arena.yaml is missing, malformed or has an invalid cell pitch."""


def load_cell_pitch(path: str) -> float:
    """Read cell_pitch_m from the shared arena.yaml."""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except OSError as e:
        raise ArenaConfigError(f'cannot read {path}: {e}') from e
    except yaml.YAMLError as e:
        raise ArenaConfigError(f'invalid YAML in {path}: {e}') from e
    if not isinstance(data, dict) or 'cell_pitch_m' not in data:
        raise ArenaConfigError(f'{path}: missing cell_pitch_m')
    pitch = data['cell_pitch_m']
    if (isinstance(pitch, bool) or not isinstance(pitch, (int, float))
            or not math.isfinite(pitch) or pitch <= 0):
        raise ArenaConfigError(
            f'{path}: cell_pitch_m must be a positive number, got {pitch!r}')
    return float(pitch)


def cell_centre(cell_x: int, cell_y: int, pitch: float) -> Tuple[float, float]:
    """Centre of cell (cell_x, cell_y) in the arena frame, in metres."""
    return cell_x * pitch, cell_y * pitch
