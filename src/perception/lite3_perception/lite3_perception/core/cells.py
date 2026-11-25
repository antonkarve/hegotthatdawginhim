"""
Arena cell grid (docs/SPEC.md section 6.2; SPEC_PERCEPTION.md section 8).

ROS-free. Cell (i, j) has its centre at (i * pitch, j * pitch) in the arena
frame; boundaries lie at (k + 0.5) * pitch. Positions are (x, y) in arena.
"""

from dataclasses import dataclass
import math
from typing import Sequence, Tuple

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


Cell = Tuple[int, int]


def _index(value: float, pitch: float) -> int:
    # Round half away from the negative side consistently, not to even.
    return int(math.floor(value / pitch + 0.5))


def snap(point: Sequence[float], pitch: float) -> Cell:
    """Cell containing point: (round(x / pitch), round(y / pitch))."""
    return _index(point[0], pitch), _index(point[1], pitch)


def margin_bias(point: Sequence[float], camera: Sequence[float], pitch: float,
                threshold_m: float, bias_m: float) -> Tuple[float, float]:
    """
    Shift a point near a cell boundary towards the camera (spec 8.1).

    Per axis: if the point is within threshold_m of a boundary, move it
    towards the camera's coordinate on that axis by bias_m, never past it.
    """
    out = []
    for p, c in zip(point[:2], camera[:2]):
        offset = p - _index(p, pitch) * pitch
        if abs(offset) > pitch / 2.0 - threshold_m:
            step = min(bias_m, abs(c - p))
            p += math.copysign(step, c - p) if c != p else 0.0
        out.append(p)
    return out[0], out[1]


def point_target_cell(point: Sequence[float], camera: Sequence[float],
                      pitch: float, threshold_m: float, bias_m: float) -> Cell:
    """Cell of a survivor or QR code: margin bias, then snap (spec 8.1)."""
    return snap(margin_bias(point, camera, pitch, threshold_m, bias_m), pitch)


def stairs_cell(point: Sequence[float], pitch: float) -> Cell:
    """Cell of a staircase: snap without bias, stairs fill a cell (8.3)."""
    return snap(point, pitch)


def terrain_cell(floor_point: Sequence[float], pitch: float) -> Cell:
    """Cell of uneven terrain from its floor-ray hit (spec 8.4)."""
    return snap(floor_point, pitch)


@dataclass(frozen=True)
class CurtainPair:
    """The two cells either side of a curtain's boundary (spec 8.5)."""

    near: Cell
    far: Cell
    midpoint: Tuple[float, float]


def _nearest_boundary(value: float, pitch: float) -> Tuple[int, float]:
    """(k, distance) of the nearest boundary (k + 0.5) * pitch."""
    k = int(math.floor(value / pitch))
    return k, abs(value - (k + 0.5) * pitch)


def curtain_pair(point: Sequence[float], camera: Sequence[float],
                 pitch: float, corner_ambiguity_m: float) -> CurtainPair:
    """
    Near and far cells of a curtain at point, seen from camera (spec 8.5).

    The curtain is on the nearest boundary line. Near a corner, where it is
    within corner_ambiguity_m of both a vertical and a horizontal boundary,
    the boundary the camera looks across wins: the axis with the larger
    camera-to-curtain distance.
    """
    x, y = point[0], point[1]
    _, dx = _nearest_boundary(x, pitch)
    _, dy = _nearest_boundary(y, pitch)
    if dx <= corner_ambiguity_m and dy <= corner_ambiguity_m:
        across_x = abs(camera[0] - x) >= abs(camera[1] - y)
    else:
        across_x = dx <= dy
    return boundary_pair(point, camera, pitch, across_x)


def boundary_pair(point: Sequence[float], camera: Sequence[float],
                  pitch: float, across_x: bool) -> CurtainPair:
    """
    Near and far cells of a boundary through point, seen from camera.

    across_x: the boundary is a line x = (k + 0.5) * pitch (the nearest one
    to point), else a line y = (k + 0.5) * pitch. Near is the cell on the
    camera's side; the midpoint is the shared boundary's.
    """
    x, y = point[0], point[1]
    kx, _ = _nearest_boundary(x, pitch)
    ky, _ = _nearest_boundary(y, pitch)
    if across_x:
        boundary = (kx + 0.5) * pitch
        j = _index(y, pitch)
        lo, hi = (kx, j), (kx + 1, j)
        near, far = (lo, hi) if camera[0] < boundary else (hi, lo)
        midpoint = (boundary, j * pitch)
    else:
        boundary = (ky + 0.5) * pitch
        i = _index(x, pitch)
        lo, hi = (i, ky), (i, ky + 1)
        near, far = (lo, hi) if camera[1] < boundary else (hi, lo)
        midpoint = (i * pitch, boundary)
    return CurtainPair(near, far, midpoint)
