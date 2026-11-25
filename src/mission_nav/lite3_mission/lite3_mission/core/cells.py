"""
Arena cell grid and cell-coverage bookkeeping (docs/SPEC.md 6.2 and 7.3).

ROS-free. Cell (i, j) has its centre at (i * pitch, j * pitch) in the arena
frame. A grid position counts as a cell once enough of its inner square is
known free in the map; its goal point is the centre when the centre is free
with robot clearance, otherwise the free point nearest the centre inside the
inner square (props may block the centre). A cell is passed when the robot
comes within reach_m of its goal point, whatever goal it is driving to.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, Iterable, List, Optional, Set, Tuple

import numpy as np
import yaml

from lite3_mission.core.grid import Grid, Transform2D

CellIndex = Tuple[int, int]
Point = Tuple[float, float]


def load_cell_pitch(path: str) -> float:
    """Read cell_pitch_m from the shared arena.yaml."""
    with open(path) as f:
        pitch = float(yaml.safe_load(f)['cell_pitch_m'])
    if pitch <= 0.0:
        raise ValueError(f'cell_pitch_m must be positive, got {pitch}')
    return pitch


def cell_of(x: float, y: float, pitch: float) -> CellIndex:
    """Return the cell containing an arena point (round half up)."""
    return (int(math.floor(x / pitch + 0.5)),
            int(math.floor(y / pitch + 0.5)))


def cell_centre(idx: CellIndex, pitch: float) -> Point:
    """Return the arena position of a cell centre."""
    return idx[0] * pitch, idx[1] * pitch


# A cell side is ('v', i, j): the boundary x = (i + 0.5) * pitch between
# cells (i, j) and (i + 1, j); or ('h', i, j): y = (j + 0.5) * pitch between
# (i, j) and (i, j + 1).
SideKey = Tuple[str, int, int]


def sides_of(idx: CellIndex) -> List[SideKey]:
    """Return the four sides of a cell: +x, -x, +y, -y."""
    i, j = idx
    return [('v', i, j), ('v', i - 1, j), ('h', i, j), ('h', i, j - 1)]


def side_cells(key: SideKey) -> Tuple[CellIndex, CellIndex]:
    """Return the two cells either side of a side."""
    axis, i, j = key
    return ((i, j), (i + 1, j)) if axis == 'v' else ((i, j), (i, j + 1))


def side_between(a: CellIndex, b: CellIndex) -> SideKey:
    """Return the side shared by two adjacent cells."""
    (ai, aj), (bi, bj) = sorted([a, b])
    if bi == ai + 1 and bj == aj:
        return ('v', ai, aj)
    if bi == ai and bj == aj + 1:
        return ('h', ai, aj)
    raise ValueError(f'cells {a} and {b} are not adjacent')


def side_segment(key: SideKey, pitch: float) -> Tuple[Point, Point]:
    """Return the arena end points of a side."""
    axis, i, j = key
    if axis == 'v':
        x = (i + 0.5) * pitch
        return (x, (j - 0.5) * pitch), (x, (j + 0.5) * pitch)
    y = (j + 0.5) * pitch
    return ((i - 0.5) * pitch, y), ((i + 0.5) * pitch, y)


@dataclass(frozen=True)
class CellParams:
    """Cell geometry and coverage parameters."""

    pitch: float
    inner_margin_m: float       # inner square = cell shrunk by this per side
    min_free_frac: float        # known-free share of the inner square
    reach_m: float              # pass radius around the goal point
    max_attempts: int           # failed goals before a cell is blocked


def inner_samples(idx: CellIndex, params: CellParams,
                  step: float) -> Tuple[np.ndarray, np.ndarray]:
    """Arena points on a lattice over the inner square, centre included."""
    half = params.pitch / 2.0 - params.inner_margin_m
    n = int(math.floor(half / step))
    offsets = np.arange(-n, n + 1) * step
    ox, oy = np.meshgrid(offsets, offsets)
    cx, cy = cell_centre(idx, params.pitch)
    return cx + ox.ravel(), cy + oy.ravel()


def free_fraction(grid: Grid, free: np.ndarray, map_from_arena: Transform2D,
                  idx: CellIndex, params: CellParams) -> float:
    """Return the known-free share of the cell's inner square."""
    ax, ay = inner_samples(idx, params, grid.resolution)
    mx, my = map_from_arena.apply(ax, ay)
    return float(np.mean(grid.sample(free, mx, my)))


def goal_point(grid: Grid, safe: np.ndarray, map_from_arena: Transform2D,
               idx: CellIndex, params: CellParams,
               target: Optional[Point] = None) -> Optional[Point]:
    """
    Return the safe arena point nearest the cell's centre, or None.

    target: another arena point to be nearest to (a dead-end cell's goal is
    set back from its centre, explore.py).
    """
    ax, ay = inner_samples(idx, params, grid.resolution)
    mx, my = map_from_arena.apply(ax, ay)
    ok = grid.sample(safe, mx, my)
    if not ok.any():
        return None
    cx, cy = target if target is not None else \
        cell_centre(idx, params.pitch)
    d2 = np.where(ok, (ax - cx) ** 2 + (ay - cy) ** 2, np.inf)
    k = int(np.argmin(d2))
    return float(ax[k]), float(ay[k])


@dataclass
class CellBook:
    """Which grid positions are cells, their goal points and coverage."""

    params: CellParams
    free_frac: Dict[CellIndex, float] = field(default_factory=dict)
    goals: Dict[CellIndex, Optional[Point]] = field(default_factory=dict)
    passed: Set[CellIndex] = field(default_factory=set)
    attempts: Dict[CellIndex, int] = field(default_factory=dict)
    blocked: Set[CellIndex] = field(default_factory=set)

    def update(self, grid: Grid, free: np.ndarray, safe: np.ndarray,
               map_from_arena: Transform2D,
               indices: Iterable[CellIndex],
               targets: Optional[Dict[CellIndex, Point]] = None) -> None:
        """
        Recompute free fraction and goal point for the given positions.

        targets: for some positions, the point their goal should be nearest
        to instead of the centre.
        """
        targets = targets or {}
        for idx in indices:
            self.free_frac[idx] = free_fraction(
                grid, free, map_from_arena, idx, self.params)
            self.goals[idx] = goal_point(
                grid, safe, map_from_arena, idx, self.params,
                targets.get(idx))

    def is_cell(self, idx: CellIndex) -> bool:
        """Return whether the position has enough known free space."""
        return self.free_frac.get(idx, 0.0) >= self.params.min_free_frac

    def observe_pose(self, ax: float, ay: float) -> List[CellIndex]:
        """Mark cells whose goal point is within reach; return new ones."""
        new = []
        for idx, goal in self.goals.items():
            if goal is None or idx in self.passed or not self.is_cell(idx):
                continue
            if math.hypot(ax - goal[0], ay - goal[1]) <= self.params.reach_m:
                self.passed.add(idx)
                new.append(idx)
        return new

    def record_failure(self, idx: CellIndex) -> bool:
        """Count a failed goal; return True if the cell is now blocked."""
        self.attempts[idx] = self.attempts.get(idx, 0) + 1
        if self.attempts[idx] >= self.params.max_attempts:
            self.blocked.add(idx)
            return True
        return False

    def uncovered(self) -> List[CellIndex]:
        """Cells not yet passed, not blocked, and with a goal point."""
        return sorted(idx for idx, goal in self.goals.items()
                      if goal is not None and self.is_cell(idx)
                      and idx not in self.passed and idx not in self.blocked)
