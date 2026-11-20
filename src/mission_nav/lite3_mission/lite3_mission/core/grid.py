"""
Occupancy grid helpers shared by cells, frontiers, walls and exploration.

ROS-free. A grid is a numpy int8 array indexed [row, col] = [y, x], with
nav_msgs/OccupancyGrid values: -1 unknown, 0..100 occupancy probability.
The map origin is assumed to have zero yaw (slam_toolbox publishes it so).
"""

from dataclasses import dataclass
import math
from typing import Tuple

import numpy as np


@dataclass(frozen=True)
class Transform2D:
    """Planar rigid transform: p_parent = R(yaw) p_child + (x, y)."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def apply(self, px, py):
        """Map child-frame points (scalars or arrays) to the parent frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (c * np.asarray(px) - s * np.asarray(py) + self.x,
                s * np.asarray(px) + c * np.asarray(py) + self.y)

    def inverse(self) -> 'Transform2D':
        """Return the inverse transform."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Transform2D(-(c * self.x + s * self.y),
                           s * self.x - c * self.y, -self.yaw)


@dataclass(frozen=True)
class GridThresholds:
    """Occupancy values: <= free_max is free, >= occupied_min is occupied."""

    free_max: int = 25
    occupied_min: int = 65


@dataclass
class Grid:
    """An occupancy grid in the map frame."""

    data: np.ndarray            # int8, shape (height, width)
    resolution: float           # metres per pixel
    origin_x: float             # map position of the corner of pixel (0, 0)
    origin_y: float

    @classmethod
    def from_flat(cls, width: int, height: int, resolution: float,
                  origin_x: float, origin_y: float, flat) -> 'Grid':
        """Build from the row-major list of an OccupancyGrid message."""
        data = np.asarray(flat, dtype=np.int8).reshape(height, width)
        return cls(data, resolution, origin_x, origin_y)

    @property
    def shape(self) -> Tuple[int, int]:
        """Return (height, width)."""
        return self.data.shape

    def to_pixel(self, x, y):
        """Return (row, col) integer arrays for map points (may be outside)."""
        col = np.floor((np.asarray(x) - self.origin_x) / self.resolution)
        row = np.floor((np.asarray(y) - self.origin_y) / self.resolution)
        return row.astype(int), col.astype(int)

    def to_world(self, row, col):
        """Return the map position of pixel centres."""
        return (self.origin_x + (np.asarray(col) + 0.5) * self.resolution,
                self.origin_y + (np.asarray(row) + 0.5) * self.resolution)

    def inside(self, row, col):
        """Return a boolean mask of pixels inside the grid."""
        h, w = self.shape
        row, col = np.asarray(row), np.asarray(col)
        return (row >= 0) & (row < h) & (col >= 0) & (col < w)

    def free(self, th: GridThresholds) -> np.ndarray:
        """Return the mask of known-free pixels."""
        return (self.data >= 0) & (self.data <= th.free_max)

    def occupied(self, th: GridThresholds) -> np.ndarray:
        """Return the mask of occupied pixels."""
        return self.data >= th.occupied_min

    def unknown(self) -> np.ndarray:
        """Return the mask of unknown pixels."""
        return self.data < 0

    def sample(self, mask: np.ndarray, x, y, outside: bool = False):
        """Look up a pixel mask at map points; points off the grid give outside."""
        row, col = self.to_pixel(x, y)
        ok = self.inside(row, col)
        out = np.full(np.shape(row), outside, dtype=bool)
        out[ok] = mask[row[ok], col[ok]]
        return out


def dilate(mask: np.ndarray, radius_px: float) -> np.ndarray:
    """Dilate a boolean mask by a disc of the given radius in pixels."""
    r = int(math.floor(radius_px))
    if r <= 0:
        return mask.copy()
    h, w = mask.shape
    padded = np.zeros((h + 2 * r, w + 2 * r), dtype=bool)
    padded[r:r + h, r:r + w] = mask
    out = np.zeros_like(mask)
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc <= radius_px * radius_px:
                out |= padded[r + dr:r + dr + h, r + dc:r + dc + w]
    return out


def safe_mask(grid: Grid, th: GridThresholds, clearance_m: float,
              extra_obstacles: np.ndarray = None) -> np.ndarray:
    """Known-free pixels at least clearance_m from any occupied pixel."""
    occ = grid.occupied(th)
    if extra_obstacles is not None:
        occ = occ | extra_obstacles
    return grid.free(th) & ~dilate(occ, clearance_m / grid.resolution)


def wavefront(passable: np.ndarray, start_rc: Tuple[int, int]) -> np.ndarray:
    """
    Return the 8-connected step distance from start over passable pixels.

    Unreached pixels are inf. Distances are in steps (one per pixel move,
    diagonal included), a cheap ranking cost rather than a true length.
    """
    dist = np.full(passable.shape, np.inf)
    r0, c0 = start_rc
    if not passable[r0, c0]:
        return dist
    reached = np.zeros_like(passable)
    reached[r0, c0] = True
    front = reached.copy()
    step = 0
    dist[r0, c0] = 0
    while front.any():
        step += 1
        grown = dilate(front, 1.5) & passable & ~reached
        dist[grown] = step
        reached |= grown
        front = grown
    return dist


def nearest_true(mask: np.ndarray, rc: Tuple[int, int],
                 max_radius_px: int) -> Tuple[int, int]:
    """Return the mask pixel nearest rc within a radius, or None."""
    r0, c0 = rc
    h, w = mask.shape
    lo_r, hi_r = max(0, r0 - max_radius_px), min(h, r0 + max_radius_px + 1)
    lo_c, hi_c = max(0, c0 - max_radius_px), min(w, c0 + max_radius_px + 1)
    rows, cols = np.nonzero(mask[lo_r:hi_r, lo_c:hi_c])
    if rows.size == 0:
        return None
    rows, cols = rows + lo_r, cols + lo_c
    d2 = (rows - r0) ** 2 + (cols - c0) ** 2
    k = int(np.argmin(d2))
    if d2[k] > max_radius_px * max_radius_px:
        return None
    return int(rows[k]), int(cols[k])
