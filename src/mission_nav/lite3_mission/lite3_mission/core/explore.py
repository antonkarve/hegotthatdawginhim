"""
Next-goal choice for exploration (P3-D1, P3-D3, P3-D4).

ROS-free. On each map update the explorer reads the wall model, paints a
virtual wall across every opening exploration must not pass, and refreshes
the cell book. The next goal is the cheapest of the uncovered cells and the
frontiers, by step distance over safe pixels from the robot; frontiers carry
a small penalty so cells win near-ties. NONE means exploration is complete.

Frontiers count only if they connect to the robot through free space without
crossing a virtual wall, so the never-mapped lab floor outside the opening
does not keep exploration alive.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, FrozenSet, List, Optional, Set, Tuple

import numpy as np

from lite3_mission.core.cells import (
    CellBook, CellIndex, CellParams, cell_of, side_segment)
from lite3_mission.core.frontiers import assign_goals, find_frontiers
from lite3_mission.core.grid import (
    Grid, GridThresholds, Transform2D, dilate, nearest_true, wavefront)
from lite3_mission.core.walls import (
    WallModel, WallParams, analyse, read_sides, window_positions)

Point = Tuple[float, float]
CELL, FRONTIER = 'cell', 'frontier'
REACHED, FAILED = 'reached', 'failed'


@dataclass(frozen=True)
class ExploreParams:
    """Exploration parameters (all from config)."""

    cells: CellParams
    walls: WallParams
    thresholds: GridThresholds
    clearance_m: float              # robot half-width plus margin
    min_frontier_size_m: float
    frontier_search_m: float        # goal search radius around a frontier
    frontier_penalty_m: float       # added to frontier cost (cells first)
    frontier_max_attempts: int      # failures before a frontier is dropped
    frontier_memory_m: float        # radius of a dropped or visited frontier
    robot_search_m: float           # find a safe start pixel within this
    virtual_wall_half_m: float      # half-thickness of a painted opening


@dataclass(frozen=True)
class Goal:
    """A goal in the map frame."""

    kind: str
    x: float
    y: float
    yaw: float
    cell: CellIndex                 # arena cell of the goal point
    cost_m: float


@dataclass
class Explorer:
    """Keeps the exploration state between map updates and goal requests."""

    params: ExploreParams
    start: CellIndex = (0, 0)
    final_cell_override: Optional[CellIndex] = None
    allowed_cells: Optional[FrozenSet[CellIndex]] = None   # None: any cell
    book: CellBook = None
    model: Optional[WallModel] = None
    map_from_arena: Transform2D = Transform2D()
    _grid: Optional[Grid] = None
    _safe: Optional[np.ndarray] = None
    _passable: Optional[np.ndarray] = None
    _frontier_marks: List[List] = field(default_factory=list)

    def __post_init__(self) -> None:
        """Create the cell book."""
        if self.book is None:
            self.book = CellBook(self.params.cells)

    # Map and pose updates

    def update_map(self, grid: Grid, map_from_arena: Transform2D) -> None:
        """Refresh the wall model, virtual walls, safe mask and cell book."""
        p = self.params
        th = p.thresholds
        self._grid = grid
        self.map_from_arena = map_from_arena
        free = grid.free(th)
        window = window_positions(self.start, p.walls.window_cells)
        # Observed positions first, for the wall model's clear-depth check.
        probe = CellBook(p.cells)
        probe.update(grid, free, np.zeros_like(free), map_from_arena,
                     window_positions(self.start, p.walls.window_cells + 1))
        observed = {c for c in probe.free_frac if probe.is_cell(c)}
        states = read_sides(grid, th, map_from_arena, p.walls, self.start)
        self.model = analyse(states, observed, p.walls, self.start)
        virtual = self._virtual_walls(grid, self.model.exclusions())
        if self.allowed_cells is not None:
            virtual |= self._outside_allowed(grid)
        occ = grid.occupied(th) | virtual
        self._passable = free & ~virtual
        self._safe = free & ~virtual & ~dilate(
            occ, p.clearance_m / grid.resolution)
        self.book.update(grid, free, self._safe, map_from_arena, window)

    def observe_pose(self, x: float, y: float) -> List[CellIndex]:
        """Mark cells passed at a map position; return newly passed ones."""
        ax, ay = self.map_from_arena.inverse().apply(x, y)
        return self.book.observe_pose(float(ax), float(ay))

    @property
    def detected_final_cell(self) -> Optional[CellIndex]:
        """Return the final cell found by opening detection, or None."""
        return None if self.model is None else self.model.final_cell

    @property
    def final_cell(self) -> Optional[CellIndex]:
        """
        Return the configured final cell if set, else the detected one.

        Owner decision 2026-11-20: the configured fallback wins while opening
        detection is unreliable; detection stays as advice and for safety.
        """
        if self.final_cell_override is not None:
            return self.final_cell_override
        return self.detected_final_cell

    def allowed(self, idx: CellIndex) -> bool:
        """
        Return whether a position may be a goal.

        Any position in the window, unless allowed_cells is given (a known
        lab layout): the virtual walls at suspected openings keep the robot
        inside, and a wrong confirmed opening must not shrink the cells to
        cover. Positions outside allowed_cells are neither goals nor needed
        for completion.
        """
        return self.allowed_cells is None or idx in self.allowed_cells

    # Goal choice

    def remaining(self) -> List[CellIndex]:
        """Return uncovered cells that may still be goals."""
        return [c for c in self.book.uncovered() if self.allowed(c)]

    def _start_pixel(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        if self._grid is None:
            return None
        r, c = self._grid.to_pixel(x, y)
        r, c = int(r), int(c)
        if not self._grid.inside(r, c):
            return None
        search = int(round(self.params.robot_search_m / self._grid.resolution))
        return nearest_true(self._safe, (r, c), search)

    def can_plan(self, x: float, y: float) -> bool:
        """Return whether a map exists and the robot is near safe space."""
        return self._start_pixel(x, y) is not None

    def next_goal(self, x: float, y: float) -> Optional[Goal]:
        """
        Return the next goal from map position (x, y), or None if done.

        Call can_plan first: None also comes back when no plan is possible.
        """
        start_rc = self._start_pixel(x, y)
        if start_rc is None:
            return None
        grid, p = self._grid, self.params
        r, c = grid.to_pixel(x, y)
        r, c = int(r), int(c)
        dist = wavefront(self._safe, start_rc)
        reachable = np.isfinite(dist)
        candidates = self._cell_candidates(grid, dist) + \
            self._frontier_candidates(grid, dist, reachable, (r, c))
        if not candidates:
            return None
        kind, gx, gy, cost = min(candidates, key=lambda k: k[3])
        ax, ay = self.map_from_arena.inverse().apply(gx, gy)
        return Goal(kind, gx, gy, math.atan2(gy - y, gx - x),
                    cell_of(float(ax), float(ay), p.cells.pitch), cost)

    def report(self, goal: Goal, outcome: str) -> None:
        """Record the outcome of a goal sent earlier."""
        if goal.kind == CELL:
            if outcome == FAILED:
                self.book.record_failure(goal.cell)
            elif self.book.is_cell(goal.cell):
                # Nav2 reached a safe point inside the cell. The book's goal
                # point may have moved since (a map update), so passing is
                # not left to observe_pose alone.
                self.book.passed.add(goal.cell)
            return
        for mark in self._frontier_marks:
            if math.hypot(mark[0] - goal.x, mark[1] - goal.y) <= \
                    self.params.frontier_memory_m:
                mark[2] += 1
                if outcome == REACHED:
                    mark[2] = self.params.frontier_max_attempts
                return
        count = self.params.frontier_max_attempts if outcome == REACHED else 1
        self._frontier_marks.append([goal.x, goal.y, count])

    # Internals

    def _cell_candidates(self, grid: Grid, dist: np.ndarray) -> List:
        out = []
        for idx in self.book.uncovered():
            if not self.allowed(idx):
                continue
            gx, gy = self.map_from_arena.apply(*self.book.goals[idx])
            r, c = grid.to_pixel(gx, gy)
            if grid.inside(r, c) and np.isfinite(dist[r, c]):
                out.append((CELL, float(gx), float(gy),
                            float(dist[r, c]) * grid.resolution))
        return out

    def _frontier_candidates(self, grid: Grid, dist: np.ndarray,
                             reachable: np.ndarray,
                             robot_rc: Tuple[int, int]) -> List:
        p = self.params
        frontiers = find_frontiers(grid, p.thresholds, p.min_frontier_size_m)
        if not frontiers:
            return []
        start = nearest_true(self._passable, robot_rc,
                             int(round(p.robot_search_m / grid.resolution)))
        if start is None:
            return []
        connected = np.isfinite(wavefront(self._passable, start))
        assign_goals(frontiers, grid, reachable, p.frontier_search_m)
        out = []
        for f in frontiers:
            if f.goal is None or self._dropped(f.goal):
                continue
            if not connected[f.pixels[:, 0], f.pixels[:, 1]].any():
                continue
            ax, ay = self.map_from_arena.inverse().apply(*f.goal)
            idx = cell_of(float(ax), float(ay), p.cells.pitch)
            if not self.allowed(idx):
                continue
            gr, gc = grid.to_pixel(*f.goal)
            out.append((FRONTIER, f.goal[0], f.goal[1],
                        float(dist[gr, gc]) * grid.resolution
                        + p.frontier_penalty_m))
        return out

    def _dropped(self, goal: Point) -> bool:
        p = self.params
        return any(m[2] >= p.frontier_max_attempts
                   and math.hypot(m[0] - goal[0], m[1] - goal[1])
                   <= p.frontier_memory_m for m in self._frontier_marks)

    def _outside_allowed(self, grid: Grid) -> np.ndarray:
        """Mask of pixels outside allowed_cells: walls for a known layout."""
        rows, cols = np.indices(grid.shape)
        mx = grid.origin_x + (cols + 0.5) * grid.resolution
        my = grid.origin_y + (rows + 0.5) * grid.resolution
        ax, ay = self.map_from_arena.inverse().apply(mx, my)
        pitch = self.params.cells.pitch
        ci = np.floor(ax / pitch + 0.5).astype(int)
        cj = np.floor(ay / pitch + 0.5).astype(int)
        inside = np.zeros(grid.shape, dtype=bool)
        for i, j in self.allowed_cells:
            inside |= (ci == i) & (cj == j)
        return ~inside

    def _virtual_walls(self, grid: Grid, sides) -> np.ndarray:
        mask = np.zeros(grid.shape, dtype=bool)
        half = self.params.virtual_wall_half_m
        step = grid.resolution / 2.0
        for key in sides:
            (x1, y1), (x2, y2) = side_segment(key, self.params.cells.pitch)
            length = math.hypot(x2 - x1, y2 - y1)
            n = int(math.ceil((length + 2 * half) / step)) + 1
            t = np.linspace(-half, length + half, n)
            m = int(math.ceil(2 * half / step)) + 1
            s = np.linspace(-half, half, m)
            tt, ss = np.meshgrid(t, s)
            ux, uy = (x2 - x1) / length, (y2 - y1) / length
            ax = x1 + tt * ux - ss * uy
            ay = y1 + tt * uy + ss * ux
            mx, my = self.map_from_arena.apply(ax.ravel(), ay.ravel())
            rows, cols = grid.to_pixel(mx, my)
            ok = grid.inside(rows, cols)
            mask[rows[ok], cols[ok]] = True
        return mask


def passed_summary(book: CellBook) -> Dict[str, Set[CellIndex]]:
    """Return passed and blocked cells (for logs and markers)."""
    return {'passed': set(book.passed), 'blocked': set(book.blocked)}
