"""
Frontier detection on the occupancy grid (SPEC_MISSION_NAV.md 2.6, P3-D1).

ROS-free. A frontier pixel is known free with an unknown 4-neighbour.
Frontier pixels are grouped 8-connected; groups shorter than
min_frontier_size_m are dropped. Each group's goal is the safe, reachable
pixel nearest its centroid within a search radius.
"""

from collections import deque
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from lite3_mission.core.grid import Grid, GridThresholds, nearest_true

Point = Tuple[float, float]


@dataclass
class Frontier:
    """One group of frontier pixels."""

    centroid: Point                 # map frame
    size_m: float                   # pixel count times resolution
    goal: Optional[Point] = None    # map frame, None if no safe reachable pixel
    pixels: Optional[np.ndarray] = None     # (n, 2) row/col of the group


def frontier_mask(grid: Grid, th: GridThresholds) -> np.ndarray:
    """Return the mask of free pixels with an unknown 4-neighbour."""
    unknown = grid.unknown()
    near = np.zeros_like(unknown)
    near[1:, :] |= unknown[:-1, :]
    near[:-1, :] |= unknown[1:, :]
    near[:, 1:] |= unknown[:, :-1]
    near[:, :-1] |= unknown[:, 1:]
    return grid.free(th) & near


def _groups(mask: np.ndarray) -> List[np.ndarray]:
    """Return 8-connected groups of mask pixels as (n, 2) row/col arrays."""
    seen = np.zeros_like(mask)
    h, w = mask.shape
    groups = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        seen[r0, c0] = True
        queue = deque([(r0, c0)])
        members = []
        while queue:
            r, c = queue.popleft()
            members.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if (0 <= rr < h and 0 <= cc < w and mask[rr, cc]
                            and not seen[rr, cc]):
                        seen[rr, cc] = True
                        queue.append((rr, cc))
        groups.append(np.array(members))
    return groups


def find_frontiers(grid: Grid, th: GridThresholds,
                   min_size_m: float) -> List[Frontier]:
    """Return frontier groups at least min_size_m long (goals unset)."""
    out = []
    for g in _groups(frontier_mask(grid, th)):
        size = len(g) * grid.resolution
        if size < min_size_m:
            continue
        x, y = grid.to_world(g[:, 0], g[:, 1])
        out.append(Frontier((float(np.mean(x)), float(np.mean(y))), size,
                            pixels=g))
    return out


def assign_goals(frontiers: List[Frontier], grid: Grid,
                 reachable: np.ndarray, search_radius_m: float) -> None:
    """Set each frontier's goal to the reachable pixel nearest its centroid."""
    radius_px = int(round(search_radius_m / grid.resolution))
    for f in frontiers:
        row, col = grid.to_pixel(*f.centroid)
        rc = nearest_true(reachable, (int(row), int(col)), radius_px)
        if rc is None:
            f.goal = None
            continue
        x, y = grid.to_world(*rc)
        f.goal = (float(x), float(y))
