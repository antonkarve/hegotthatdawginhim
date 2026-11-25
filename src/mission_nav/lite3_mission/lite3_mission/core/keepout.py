"""
Keepout mask for Nav2's KeepoutFilter (SPEC_MISSION_NAV.md 5.3).

ROS-free. Builds an occupancy mask in the map frame that marks whole arena
cells, grown by a margin, as keepout (100); everything else is unknown (-1).
Humble's KeepoutFilter skips unknown mask cells but writes any other value,
including 0, over master cells that are unknown, which would turn unmapped
space into free space for the planner. The mask
covers only the bounding box of those cells, since KeepoutFilter ignores
costmap cells outside the mask. Used for cells the robot must never enter in
lab runs (the stairs cell while stairs are not tested).
"""

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

import numpy as np

from lite3_mission.core.cells import CellIndex, cell_centre
from lite3_mission.core.grid import Transform2D

KEEPOUT, CLEAR = 100, -1   # CLEAR: OccupancyGrid unknown, ignored by the filter


@dataclass(frozen=True)
class Mask:
    """A keepout mask: row-major data, row 0 at origin_y (map convention)."""

    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    data: List[int]


def cell_pairs(flat: Sequence[int]) -> List[CellIndex]:
    """Turn a flat [i0, j0, i1, j1, ...] parameter into cell indices."""
    if len(flat) % 2:
        raise ValueError('cell list must hold [i, j] pairs')
    return [(int(flat[k]), int(flat[k + 1])) for k in range(0, len(flat), 2)]


def build_mask(cells: Sequence[CellIndex], pitch: float, margin_m: float,
               map_from_arena: Transform2D, resolution: float) -> Mask:
    """
    Return a mask marking each cell grown by margin_m as keepout.

    Pixels are keepout when their centre lies in the grown square, taken in
    the arena frame, so the arena's yaw in the map is respected.
    """
    if resolution <= 0.0 or pitch <= 0.0 or margin_m < 0.0:
        raise ValueError('resolution and pitch > 0, margin >= 0')
    half = pitch / 2.0 + margin_m
    if not cells:
        return Mask(0.0, 0.0, resolution, 1, 1, [CLEAR])
    corners: List[Tuple[float, float]] = []
    for idx in cells:
        cx, cy = cell_centre(idx, pitch)
        corners += [(cx + dx, cy + dy) for dx in (-half, half)
                    for dy in (-half, half)]
    ax = np.array([c[0] for c in corners])
    ay = np.array([c[1] for c in corners])
    mx, my = map_from_arena.apply(ax, ay)
    x0 = math.floor(float(mx.min()) / resolution) * resolution
    y0 = math.floor(float(my.min()) / resolution) * resolution
    width = int(math.ceil((float(mx.max()) - x0) / resolution)) + 1
    height = int(math.ceil((float(my.max()) - y0) / resolution)) + 1
    cols, rows = np.meshgrid(np.arange(width), np.arange(height))
    px = x0 + (cols + 0.5) * resolution
    py = y0 + (rows + 0.5) * resolution
    qx, qy = map_from_arena.inverse().apply(px, py)
    inside = np.zeros((height, width), dtype=bool)
    for idx in cells:
        cx, cy = cell_centre(idx, pitch)
        inside |= (np.abs(qx - cx) <= half) & (np.abs(qy - cy) <= half)
    data = np.where(inside, KEEPOUT, CLEAR).astype(int).ravel().tolist()
    return Mask(x0, y0, resolution, width, height, data)


def _pixel_centres(mask: Mask) -> Tuple[np.ndarray, np.ndarray]:
    cols, rows = np.meshgrid(np.arange(mask.width), np.arange(mask.height))
    return (mask.origin_x + (cols + 0.5) * mask.resolution,
            mask.origin_y + (rows + 0.5) * mask.resolution)


def cells_pixels(mask: Mask, cells: Sequence[CellIndex], pitch: float,
                 margin_m: float, map_from_arena: Transform2D) -> np.ndarray:
    """Return which pixels of mask lie in the given cells grown by margin_m."""
    px, py = _pixel_centres(mask)
    qx, qy = map_from_arena.inverse().apply(px, py)
    half = pitch / 2.0 + margin_m
    inside = np.zeros((mask.height, mask.width), dtype=bool)
    for idx in cells:
        cx, cy = cell_centre(idx, pitch)
        inside |= (np.abs(qx - cx) <= half) & (np.abs(qy - cy) <= half)
    return inside


def footprint_pixels(mask: Mask, pose: Transform2D, half_length_m: float,
                     half_width_m: float, margin_m: float) -> np.ndarray:
    """Return which pixels of mask lie under the robot's footprint (+ margin)."""
    px, py = _pixel_centres(mask)
    bx, by = pose.inverse().apply(px, py)
    return (np.abs(bx) <= half_length_m + margin_m) & \
        (np.abs(by) <= half_width_m + margin_m)


def carve(mask: Mask, region: np.ndarray) -> Mask:
    """Return mask with its keepout pixels inside region cleared."""
    data = np.array(mask.data, dtype=int).reshape(mask.height, mask.width)
    data[region & (data == KEEPOUT)] = CLEAR
    return Mask(mask.origin_x, mask.origin_y, mask.resolution, mask.width,
                mask.height, data.ravel().tolist())
