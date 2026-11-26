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

The final cell, once known, is kept for last (booklet v6.3: the ground run
ends there): it is no ordinary goal, and when nothing else is left a FINAL
goal leads to it. Stairs cells (from the stairs registry) are closed to
Nav2 goals and paths. When neither an ordinary goal nor the final cell can
be reached, a STAIRS goal gives the line-up point in the cell before stairs
not yet crossed and the crossing direction.

Terrain cells (perception's hints, through the stairs registry) are closed
to Nav2 as well and crossed by a scripted behaviour: when no ordinary goal
is left on the robot's side, a TERRAIN goal gives the line-up point and the
route through the cell, as long as the cell has not been crossed or
something is left to do beyond it. They are crossed in either direction, as
often as needed; stairs once only. A CURTAIN goal does the same for a cell
side that perception reports as a curtain and the map shows as a wall
(PLAN_P5_MISSION_NAV.md, P5-D3 to P5-D5, P5-D8).

The cell behind a curtain is taken as a terrain cell (owner, 2026-11-25; the
stairs registry adds it), so a curtain push ends with the robot standing
inside a terrain cell. Whenever the robot stands in a terrain cell, the
next goal is the way out of it: a TERRAIN goal whose route starts at that
cell's centre.
"""

from dataclasses import dataclass, field, replace
import math
from typing import Dict, FrozenSet, List, Optional, Set, Tuple

import numpy as np

from lite3_mission.core.cells import (
    cell_centre, CellBook, CellIndex, CellParams, cell_of, side_between,
    side_segment, SideKey)
from lite3_mission.core.frontiers import assign_goals, find_frontiers
from lite3_mission.core.grid import (
    Grid, GridThresholds, Transform2D, dilate, nearest_true, wavefront)
from lite3_mission.core.walls import (
    analyse, edge_padded, OPEN, read_sides, side_state, WALL, WallModel,
    WallParams, window_positions)

Point = Tuple[float, float]
CELL, FRONTIER, FINAL, STAIRS = 'cell', 'frontier', 'final', 'stairs'
TERRAIN, CURTAIN = 'terrain', 'curtain'
DIRECTIONS = ((1, 0), (-1, 0), (0, 1), (0, -1))
REACHED, FAILED = 'reached', 'failed'
# Why a cell that was seen has not been reached (Explorer.unreached).
NO_ROOM = 'no point with the clearance'
GOAL_FAILED = 'goals failed'
NO_PATH = 'no safe path'
NOT_CROSSED = 'terrain not crossed'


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
    lineup_distance_m: float = 0.51  # stairs line-up, before the cell side
    lineup_search_m: float = 0.15   # safe pixel this near the line-up point
    stairs_side_band_m: float = 0.08    # band read across a stairs cell side
    stairs_walled_sides: bool = True    # offer sides the map reads as a wall
    final_centre_tol_m: float = 0.0     # a final goal reached farther than this
    #                                     from the middle of the final cell
    #                                     is followed by a nearer one (0: any
    #                                     point in the cell ends the run)
    stairs_refused_within_m: float = 0.0    # a crossing failed this near the
    #                                 line-up goal was refused there: that
    #                                 side is given up at once (0: off)
    stairs_retry_from_cell: bool = False    # an approach to the stairs lost
    #                                 on the way is tried again from the
    #                                 middle of a passed cell, not from
    #                                 where it stopped
    stairs_retry_min_m: float = 0.3     # that cell's goal point lies at least
    #                                     this far from where it stopped
    cell_route_via_centres: bool = False    # the same for the way to a cell
    #                                 goal (a pocket beside the robot's cell
    #                                 is otherwise entered by a hairpin
    #                                 round the wall end between them)
    stairs_route_via_centres: bool = False  # the way to the stairs' line-up
    #                                 point turns only in cell centres: a
    #                                 goal in each cell where the route
    #                                 through passed cells changes direction
    turn_penalty_m: float = 1.0     # a terrain route with a turn costs this more
    curtain_early: bool = False     # a curtain between a passed cell and one
    #                                 not passed is a goal like a cell's, as
    #                                 soon as it is the nearest thing to do
    #                                 (False: only when nothing else is left)
    final_boundary_stop_m: float = 0.51  # with the final boundary (tape) known,
    #                                      the final goal is this far short of
    #                                      the tape, inside the final cell
    dead_end_setback_m: float = 0.0     # in a dead-end cell the robot stops
    #                                     this far short of the centre, towards
    #                                     the way out (0: at the centre)
    start_prior_sides: Tuple[Tuple[int, int], ...] = ()     # prior walls of
    #                                     the start cell, as arena directions
    #                                     from it ((-1, 0) back, (0, 1) left,
    #                                     (0, -1) right); when any is given the
    #                                     side ahead (+i) is never closed by
    #                                     exploration. (): off


@dataclass(frozen=True)
class Goal:
    """A goal in the map frame."""

    kind: str
    x: float
    y: float
    yaw: float
    cell: CellIndex                 # arena cell of the goal point
    cost_m: float
    route: Tuple[Point, ...] = ()   # TERRAIN, CURTAIN: map points to walk
    door: Tuple = ()                # TERRAIN, CURTAIN: which crossing it is


@dataclass
class Explorer:
    """Keeps the exploration state between map updates and goal requests."""

    params: ExploreParams
    start: CellIndex = (0, 0)
    final_cell_override: Optional[CellIndex] = None
    # Perception's final boundary hint: (final cell, cell beyond the opening,
    # measured tape midpoint), arena frame (docs/SPEC.md 7.3, 2026-11-25).
    final_boundary: Optional[Tuple[CellIndex, CellIndex, Point]] = None
    allowed_cells: Optional[FrozenSet[CellIndex]] = None   # None: any cell
    book: CellBook = None
    model: Optional[WallModel] = None
    map_from_arena: Transform2D = Transform2D()
    _grid: Optional[Grid] = None
    _safe: Optional[np.ndarray] = None
    _passable: Optional[np.ndarray] = None
    _frontier_marks: List[List] = field(default_factory=list)
    stairs_cells: FrozenSet[CellIndex] = frozenset()
    _stairs_done: Set[CellIndex] = field(default_factory=set)
    _stairs_failures: Dict[Tuple, int] = field(default_factory=dict)
    _final_done: bool = False
    _final_off: Optional[float] = None      # last final goal reached: m from
    #                                         the middle of the cell
    _final_failures: int = 0
    terrain_cells: FrozenSet[CellIndex] = frozenset()
    curtain_sides: FrozenSet[Tuple[CellIndex, CellIndex]] = frozenset()
    _terrain_done: Set[CellIndex] = field(default_factory=set)
    _curtains_done: Set[Tuple] = field(default_factory=set)
    _door_failures: Dict[Tuple, int] = field(default_factory=dict)
    _terrain_way_in: Dict[CellIndex, CellIndex] = field(default_factory=dict)
    _priors: FrozenSet[SideKey] = frozenset()   # prior walls now in force
    _stairs_stopped_at: Optional[Point] = None  # where an approach was lost
    _back_goal: Optional[Goal] = None           # the goal away from there
    _via_goal: Optional[Goal] = None            # a turn on the way to stairs
    _via_key: Tuple = ()                        # (stairs cell, side) it serves
    _via_off: Set[Tuple] = field(default_factory=set)  # sides approached direct
    _priors_opened: Set[SideKey] = field(default_factory=set)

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
        self._priors = self._prior_walls(states)
        states.update({s: WALL for s in self._priors})
        self.model = analyse(states, observed, p.walls, self.start,
                             set(self.book.passed), self._front_kept_open())
        virtual = self._virtual_walls(grid, self._exclusions())
        if self.allowed_cells is not None:
            virtual |= self._outside_allowed(grid)
        if self.stairs_cells or self.terrain_cells:
            virtual |= self._cell_mask(
                grid, self.stairs_cells | self.terrain_cells)
        occ = grid.occupied(th) | virtual
        self._passable = free & ~virtual
        self._safe = free & ~virtual & ~dilate(
            occ, p.clearance_m / grid.resolution)
        targets = {c: t for c in window
                   for t in [self._dead_end_point(c)] if t is not None}
        if self.final_boundary is not None and \
                self.final_cell_override is None:
            targets[self.final_boundary[0]] = self._final_target()
        self.book.update(grid, free, self._safe, map_from_arena, window,
                         targets)

    def _prior_walls(self, states: Dict[SideKey, str]) -> FrozenSet[SideKey]:
        """
        Return the start cell's prior walls still in force.

        The operator places the robot in the start cell facing an opening;
        its other sides are assumed to be walls before the lidar has seen
        them (owner, 2026-11-26), so no goal or frontier lies behind the
        start and the start cell is a dead end. Not every one of those walls
        need exist: a side the map shows open drops its prior wall for the
        rest of the run, so a missing wall never hides a real way out.
        """
        out = set()
        for d in self.params.start_prior_sides:
            side = side_between(self.start,
                                (self.start[0] + d[0], self.start[1] + d[1]))
            if states.get(side) == OPEN:
                self._priors_opened.add(side)
            if side not in self._priors_opened:
                out.add(side)
        return frozenset(out)

    def _front_kept_open(self) -> FrozenSet[SideKey]:
        """Return the side ahead of the start if prior walls are on."""
        if not self.params.start_prior_sides:
            return frozenset()
        return frozenset({side_between(
            self.start, (self.start[0] + 1, self.start[1]))})

    @property
    def prior_walls(self) -> FrozenSet[SideKey]:
        """Return the start cell's prior walls now in force (for markers)."""
        return self._priors

    def _exclusions(self) -> List[SideKey]:
        """
        Return the sides exploration treats as walls.

        The wall model's (suspected openings, and the final cell's other
        sides when the arena shape gave its doorway), the start cell's
        prior walls, plus the final boundary: the robot never crosses the
        tape (docs/SPEC.md 7.3). With a final boundary for another cell
        than the wall model's final cell, that cell's doorway walls are
        dropped, since they would close it. The side ahead of the start is
        never closed by the wall model while prior walls are on.
        """
        model = self.model
        front = self._front_kept_open()
        if self.final_boundary is None:
            out = [s for s in model.exclusions() if s not in front]
        else:
            near, far, _ = self.final_boundary
            out = [s for s in (model.exclusions() if model.final_cell == near
                               else model.suspected) if s not in front]
            side = side_between(near, far)
            if side not in out:
                out.append(side)
        out += [s for s in sorted(self._priors) if s not in out]
        return out

    def _final_target(self) -> Point:
        """
        Return where the run ends with the final boundary known (arena).

        final_boundary_stop_m short of the measured tape midpoint, back
        towards the final cell's inside. The tape position shares the
        robot's own pose error, so this holds where the cell grid has
        drifted (docs/SPEC.md 7.3).
        """
        near, far, (tx, ty) = self.final_boundary
        dx, dy = near[0] - far[0], near[1] - far[1]
        d = self.params.final_boundary_stop_m
        return tx + d * dx, ty + d * dy

    def _dead_end_point(self, cell: CellIndex) -> Optional[Point]:
        """
        Return where the robot stops in a dead-end cell (arena), or None.

        A dead end has one side the map shows open and three it shows as
        walls. The robot must never be so deep in one that it cannot turn
        round (owner, 2026-11-25): its goal lies dead_end_setback_m short
        of the centre, towards the open side, so that arriving anywhere
        within Nav2's goal tolerance leaves it no deeper than the centre,
        the one place with room to turn. Not the final cell: the run ends in
        its middle, facing out.
        """
        p = self.params
        if p.dead_end_setback_m <= 0.0 or self.model is None or \
                cell == self.final_cell:
            return None
        closed = set(self.model.exclusions()) - self._front_kept_open()
        ways = []
        for d in DIRECTIONS:
            side = side_between(cell, (cell[0] + d[0], cell[1] + d[1]))
            state = WALL if side in closed else \
                self.model.states.get(side)
            if state == OPEN:
                ways.append(d)
            elif state != WALL:
                return None                 # not known yet
        if len(ways) != 1:
            return None
        cx, cy = cell_centre(cell, p.cells.pitch)
        return (cx + p.dead_end_setback_m * ways[0][0],
                cy + p.dead_end_setback_m * ways[0][1])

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
        if self.final_boundary is not None:
            return self.final_boundary[0]
        return self.detected_final_cell

    def final_heading(self) -> Optional[float]:
        """
        Return the map heading that faces the final cell's opening, or None.

        The robot ends the run standing in the final cell facing its
        missing wall (owner, 2026-11-25). The opening is the side of the
        final cell that is the confirmed opening, a suspected opening, or,
        when the arena block gave the doorway, a side other than the doorway
        that reads open. None unless exactly one side qualifies (e.g. the
        cell's sides are not mapped yet).
        """
        cell, model = self.final_cell, self.model
        if self.final_boundary is not None and \
                cell == self.final_boundary[0]:
            far = self.final_boundary[1]
            yaw = math.atan2(far[1] - cell[1], far[0] - cell[0]) + \
                self.map_from_arena.yaw
            return math.atan2(math.sin(yaw), math.cos(yaw))
        if cell is None or model is None:
            return None
        found = []
        for d in DIRECTIONS:
            side = side_between(cell, (cell[0] + d[0], cell[1] + d[1]))
            if side == model.door:
                continue
            if side == model.opening or side in model.suspected or (
                    model.door is not None
                    and model.states.get(side) == OPEN):
                found.append(d)
        if len(found) != 1:
            return None
        d = found[0]
        yaw = math.atan2(d[1], d[0]) + self.map_from_arena.yaw
        return math.atan2(math.sin(yaw), math.cos(yaw))

    def allowed(self, idx: CellIndex) -> bool:
        """
        Return whether a position may be a goal.

        Any position in the window, unless allowed_cells is given (a known
        lab layout): the virtual walls at suspected openings keep the robot
        inside, and a wrong confirmed opening must not shrink the cells to
        cover. Positions outside allowed_cells are neither goals nor needed
        for completion.
        """
        if idx in self.stairs_cells or idx in self.terrain_cells:
            return False
        return self.allowed_cells is None or idx in self.allowed_cells

    # Goal choice

    def remaining(self) -> List[CellIndex]:
        """Return uncovered cells that may still be goals (final cell last)."""
        return [c for c in self.book.uncovered() if self.allowed(c)]

    def _ordinary(self, idx: CellIndex) -> bool:
        return self.allowed(idx) and idx != self.final_cell

    def _robot_pixel(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        """
        Return the robot's map pixel, clamped onto the map edge.

        At start-up the map holds only what is ahead of the robot, and a
        small backward step leaves the robot just off the map (seen
        2026-11-24); within robot_search_m it plans from the edge pixel.
        """
        if self._grid is None:
            return None
        g = self._grid
        r, c = g.to_pixel(x, y)
        r, c = int(r), int(c)
        h, w = self._safe.shape
        rc, cc = min(max(r, 0), h - 1), min(max(c, 0), w - 1)
        if math.hypot(rc - r, cc - c) * g.resolution > \
                self.params.robot_search_m:
            return None
        return rc, cc

    def _start_pixel(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        rc = self._robot_pixel(x, y)
        if rc is None:
            return None
        search = int(round(self.params.robot_search_m / self._grid.resolution))
        return nearest_true(self._safe, rc, search)

    def _robot_cell(self, x: float, y: float) -> CellIndex:
        ax, ay = self.map_from_arena.inverse().apply(x, y)
        return cell_of(float(ax), float(ay), self.params.cells.pitch)

    def can_plan(self, x: float, y: float) -> bool:
        """
        Return whether a map exists and the robot is near safe space.

        Also true inside a terrain cell, which has no safe space of its
        own: the plan there is the way out.
        """
        if self._grid is not None and \
                self._robot_cell(x, y) in self.terrain_cells:
            return True
        return self._start_pixel(x, y) is not None

    def next_goal(self, x: float, y: float) -> Optional[Goal]:
        """
        Return the next goal from map position (x, y), or None if done.

        Call can_plan first: None also comes back when no plan is possible.
        """
        if self._grid is not None:
            here = self._robot_cell(x, y)
            if here in self.terrain_cells:
                return self._terrain_exit_goal(self._grid, here)
        start_rc = self._start_pixel(x, y)
        if start_rc is None:
            return None
        grid, p = self._grid, self.params
        r, c = self._robot_pixel(x, y)
        dist = wavefront(self._safe, start_rc)
        reachable = np.isfinite(dist)
        if p.curtain_early:
            # Owner, 2026-11-27: the robot may be driven by hand to a cell
            # beside a curtain; starting there it goes through at once,
            # before anything else.
            first = self._curtain_goal(grid, dist, early=True,
                                       here=self._robot_cell(x, y))
            if first is not None:
                return first
        candidates = self._cell_candidates(grid, dist) + \
            self._frontier_candidates(grid, dist, reachable, (r, c))
        if not candidates and self._stairs_stopped_at is not None:
            back = self._back_to_cell_goal(grid, dist, x, y)
            if back is not None:
                return back
        if not candidates:
            return self._terrain_goal(grid, dist) or \
                self._curtain_goal(grid, dist) or \
                self._final_goal(grid, dist, x, y) or \
                self._via_or_stairs(self._stairs_goal(grid, dist), grid,
                                    dist, x, y)
        kind, gx, gy, cost = min(candidates, key=lambda k: k[3])
        if p.curtain_early:
            # Owner, 2026-11-27: with the cell on one side of a curtain
            # explored, the robot goes through to the other side; not after
            # everything else.
            curtain = self._curtain_goal(grid, dist, early=True)
            if curtain is not None and curtain.cost_m <= cost:
                return curtain
        ax, ay = self.map_from_arena.inverse().apply(gx, gy)
        idx = cell_of(float(ax), float(ay), p.cells.pitch)
        if kind == CELL and p.cell_route_via_centres and \
                (idx, CELL) not in self._via_off:
            turn = self._turn_goal(
                self._cell_route(self._robot_cell(x, y), idx), (idx, CELL),
                grid, dist)
            if turn is not None:
                return turn
        return Goal(kind, gx, gy, math.atan2(gy - y, gx - x), idx, cost)

    def _back_to_cell_goal(self, grid: Grid, dist: np.ndarray, x: float,
                           y: float) -> Optional[Goal]:
        """
        Return a goal in the passed cell nearest where a stairs approach stopped.

        An approach lost on the way (competition simulation, 2026-11-26:
        stuck about 1.5 m short of the line-up point, Nav2's back-up refused)
        was tried again from the same spot and lost again within seconds.
        Going back to a passed cell's goal point first, a known safe spot,
        gives the next approach a fresh start. Served once per lost approach.
        """
        p = self.params
        sx, sy = self._stairs_stopped_at
        self._stairs_stopped_at = None
        best = None
        for idx in self.book.passed:
            if idx in self.stairs_cells or idx in self.terrain_cells or \
                    not self.allowed(idx):
                continue
            goal = self.book.goals.get(idx) or cell_centre(idx, p.cells.pitch)
            gx, gy = self.map_from_arena.apply(*goal)
            gap = math.hypot(float(gx) - sx, float(gy) - sy)
            if gap < p.stairs_retry_min_m:
                continue
            r, c = grid.to_pixel(float(gx), float(gy))
            if not grid.inside(r, c) or not np.isfinite(dist[r, c]):
                continue
            if best is None or gap < best[0]:
                best = (gap, idx, float(gx), float(gy),
                        float(dist[r, c]) * grid.resolution)
        if best is None:
            return None
        _, idx, gx, gy, cost = best
        self._back_goal = Goal(CELL, gx, gy, math.atan2(gy - y, gx - x), idx,
                               cost)
        return self._back_goal

    def is_back_goal(self, goal: Optional[Goal]) -> bool:
        """Return whether goal leads back to a cell before the stairs again."""
        return goal is not None and goal is self._back_goal

    def _final_goal(self, grid: Grid, dist: np.ndarray, x: float,
                    y: float) -> Optional[Goal]:
        """Return the goal in the final cell if it is known and reachable."""
        idx = self.final_cell
        if idx is None or not self.allowed(idx) or self._final_done or \
                self._final_failures >= self.params.cells.max_attempts or \
                self.book.goals.get(idx) is None:
            return None
        gx, gy = self.map_from_arena.apply(*self.book.goals[idx])
        r, c = grid.to_pixel(gx, gy)
        if not grid.inside(r, c) or not np.isfinite(dist[r, c]):
            return None
        return Goal(FINAL, float(gx), float(gy), math.atan2(gy - y, gx - x),
                    idx, float(dist[r, c]) * grid.resolution)

    def _stairs_goal(self, grid: Grid, dist: np.ndarray) -> Optional[Goal]:
        """
        Return the nearest line-up point before stairs not yet crossed.

        The approach is from any side whose line-up point can be reached.
        Sides with no wall on their line, and none on the opposite side
        (the way out), are tried first; the stairs cell's sides are read in
        a narrow band (stairs_side_band_m), so that the second riser, a
        tread inside the cell, does not count as a wall. The line-up point
        lies lineup_distance_m before the side, on the line through the two
        cell centres; the goal yaw is the crossing direction. A side from
        which the approach or the crossing failed max_attempts times is
        left out, and so is one where the crossing was refused at the
        line-up point (report). With stairs_walled_sides false, a side
        with a wall on its line or on the opposite side is never offered:
        without the ToF the crossing's own wall check cannot see a wall
        nearer than the scan's minimum range (history 2026-11-25).

        Stairs are crossed one way only: none is offered once the start
        cell can no longer be reached from the robot, which means it is
        already on the far side (by a crossing, or driven over by hand).
        """
        p = self.params
        home = self.book.goals.get(self.start)
        if home is not None:
            hr, hc = grid.to_pixel(*self.map_from_arena.apply(*home))
            if grid.inside(hr, hc) and not np.isfinite(dist[hr, hc]):
                return None
        pitch = p.cells.pitch
        search = int(round(p.lineup_search_m / grid.resolution))
        best = None
        narrow = replace(p.walls, band_m=p.stairs_side_band_m)
        padded, free, occ = edge_padded(grid, p.thresholds)
        for cell in sorted(self.stairs_cells - self._stairs_done):
            for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                if self._stairs_failures.get((cell, d), 0) >= \
                        p.cells.max_attempts:
                    continue
                near = (cell[0] - d[0], cell[1] - d[1])
                far = (cell[0] + d[0], cell[1] + d[1])
                ax = (cell[0] - 0.5 * d[0]) * pitch - d[0] * p.lineup_distance_m
                ay = (cell[1] - 0.5 * d[1]) * pitch - d[1] * p.lineup_distance_m
                mx, my = self.map_from_arena.apply(ax, ay)
                r, c = grid.to_pixel(float(mx), float(my))
                if not grid.inside(int(r), int(c)):
                    continue
                rc = nearest_true(self._safe, (int(r), int(c)), search)
                if rc is None or not np.isfinite(dist[rc]):
                    continue
                # Sides that read as a wall come last, not never: the map
                # of a stairs cell is unreliable, and the crossing itself
                # refuses a wall before anything changes.
                walled = sum(
                    side_between(a, b) in self._priors or side_state(
                        padded, free, occ, self.map_from_arena,
                        side_between(a, b), narrow) == WALL
                    for a, b in ((near, cell), (cell, far)))
                if walled and not p.stairs_walled_sides:
                    continue
                cost = float(dist[rc]) * grid.resolution
                if best is None or (walled, cost) < best[0]:
                    gx, gy = grid.to_world(rc[0], rc[1])
                    yaw = math.atan2(d[1], d[0]) + self.map_from_arena.yaw
                    best = ((walled, cost),
                            Goal(STAIRS, float(gx), float(gy), yaw, cell,
                                 cost))
        return None if best is None else best[1]

    def _stairs_key(self, goal: Goal) -> Tuple:
        a = goal.yaw - self.map_from_arena.yaw
        return (goal.cell, (int(round(math.cos(a))), int(round(math.sin(a)))))

    def _cell_route(self, start: CellIndex, end: CellIndex
                    ) -> Optional[List[CellIndex]]:
        """
        Return cells from start to end through passed cells, or None.

        A step crosses only a side the wall model reads as open; stairs,
        terrain and cells not allowed are left out.
        """
        if self.model is None:
            return None
        usable = {c for c in self.book.passed | {start, end}
                  if c not in self.stairs_cells and
                  c not in self.terrain_cells and
                  (c in (start, end) or self.allowed(c))}
        prev: Dict[CellIndex, Optional[CellIndex]] = {start: None}
        queue = [start]
        while queue:
            c = queue.pop(0)
            if c == end:
                route = [c]
                while prev[route[-1]] is not None:
                    route.append(prev[route[-1]])
                return route[::-1]
            for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nb = (c[0] + d[0], c[1] + d[1])
                if nb in usable and nb not in prev and \
                        self.model.states.get(side_between(c, nb)) == OPEN \
                        and side_between(c, nb) not in self._priors:
                    prev[nb] = c
                    queue.append(nb)
        return None

    def _via_or_stairs(self, stairs: Optional[Goal], grid: Grid,
                       dist: np.ndarray, x: float,
                       y: float) -> Optional[Goal]:
        """
        Return a goal in the next cell where the way to stairs turns, or stairs.

        Nav2's shortest path turns at wall ends, and in a gap of one cell
        (competition simulation, 2026-11-26: the 1.02 m gap between the
        wall ends at (1.53, 0.51) and (2.55, 0.51)) the 0.40 m inflation
        leaves 0.22 m to turn a 0.57 x 0.39 m robot: it wedged there. A
        goal in the centre of each cell where the route through passed
        cells changes direction makes the turns there, 0.5 m from the
        walls. The goal faces the next leg, so Nav2 turns on the spot.
        Asked again after each one, from wherever the robot then is; a side
        whose turn goal failed is approached directly from then on.
        """
        if stairs is None or not self.params.stairs_route_via_centres:
            return stairs
        key = self._stairs_key(stairs)
        if key in self._via_off:
            return stairs
        d = key[1]
        near = (stairs.cell[0] - d[0], stairs.cell[1] - d[1])
        turn = self._turn_goal(
            self._cell_route(self._robot_cell(x, y), near), key, grid, dist)
        return stairs if turn is None else turn

    def _turn_goal(self, route: Optional[List[CellIndex]], key: Tuple,
                   grid: Grid, dist: np.ndarray) -> Optional[Goal]:
        """
        Return a goal in the first cell where a route turns, or None.

        The goal lies in the cell's centre and faces the next leg. key says
        what the route leads to: (stairs cell, side) or (cell, CELL).
        """
        if route is None:
            return None
        for k in range(1, len(route) - 1):
            a, b, c = route[k - 1], route[k], route[k + 1]
            if (b[0] - a[0], b[1] - a[1]) == (c[0] - b[0], c[1] - b[1]):
                continue
            rc = self._centre_pixel(grid, b)
            if rc is None or not np.isfinite(dist[rc]):
                return None
            gx, gy = grid.to_world(rc[0], rc[1])
            yaw = math.atan2(c[1] - b[1], c[0] - b[0]) + \
                self.map_from_arena.yaw
            self._via_goal = Goal(CELL, float(gx), float(gy), yaw, b,
                                  float(dist[rc]) * grid.resolution)
            self._via_key = key
            return self._via_goal
        return None

    def is_via_goal(self, goal: Optional[Goal]) -> bool:
        """Return whether goal is a turn on the way to stairs or a cell."""
        return goal is not None and goal is self._via_goal

    def via_target(self) -> Optional[CellIndex]:
        """Return the cell (stairs or cell goal) the turn goal leads to."""
        return self._via_key[0] if self._via_key else None

    def via_to_stairs(self) -> bool:
        """Return whether the turn goal leads to stairs (not a cell goal)."""
        return bool(self._via_key) and self._via_key[1] != CELL

    # Terrain cells and curtains: crossed by a scripted behaviour

    def _centre_pixel(self, grid: Grid, cell: CellIndex
                      ) -> Optional[Tuple[int, int]]:
        """Return the safe pixel nearest a cell's centre, or None."""
        pitch = self.params.cells.pitch
        mx, my = self.map_from_arena.apply(cell[0] * pitch, cell[1] * pitch)
        r, c = grid.to_pixel(float(mx), float(my))
        if not grid.inside(int(r), int(c)):
            return None
        search = int(round(self.params.lineup_search_m / grid.resolution))
        return nearest_true(self._safe, (int(r), int(c)), search)

    def _centre_map(self, cell: CellIndex) -> Point:
        pitch = self.params.cells.pitch
        mx, my = self.map_from_arena.apply(cell[0] * pitch, cell[1] * pitch)
        return float(mx), float(my)

    def _left_beyond(self, grid: Grid, cell: CellIndex,
                     skip_terrain: FrozenSet[CellIndex] = frozenset()
                     ) -> bool:
        """
        Return whether anything is left to do from a cell's centre.

        An ordinary cell or frontier to cover, the final cell, stairs not
        yet crossed, or another terrain cell not yet crossed. A centre that
        is not mapped free yet counts: nothing is known beyond it.
        """
        start = self._centre_pixel(grid, cell)
        if start is None:
            return True
        dist = wavefront(self._safe, start)
        if self._cell_candidates(grid, dist) or self._frontier_candidates(
                grid, dist, np.isfinite(dist), start):
            return True
        mx, my = grid.to_world(start[0], start[1])
        if self._final_goal(grid, dist, float(mx), float(my)) is not None \
                or self._stairs_goal(grid, dist) is not None:
            return True
        return any(self._terrain_routes(grid, dist, t)
                   for t in self.terrain_cells - self._terrain_done
                   - skip_terrain)

    def _terrain_routes(self, grid: Grid, dist: np.ndarray,
                        cell: CellIndex) -> List[Tuple]:
        """
        Return the ways through a terrain cell from where dist is finite.

        Each is (entry direction, exit direction, line-up pixel). The entry
        is from a neighbouring cell whose centre can be reached, through a
        side that is not a wall; the exit is any other side that is not a
        wall: straight on, or left or right with a turn at the centre.
        Turning on a terrain cell is allowed since the pipe and the slots
        left the course (owner, 2026-11-25; until then a cell that could be
        crossed straight was never turned in). The sides are read with the
        ordinary band, so a wall the map has up to side_band_m off the grid
        line still counts: with the narrow stairs band a terrain cell
        reported beyond the outer wall was walked into (integrated
        simulation, 2026-11-25).
        """
        p = self.params
        padded, free, occ = edge_padded(grid, p.thresholds)

        def walled(a: CellIndex, b: CellIndex) -> bool:
            side = side_between(a, b)
            return side in self._priors or side_state(
                padded, free, occ, self.map_from_arena, side, p.walls) == WALL

        out = []
        for d in DIRECTIONS:
            near = (cell[0] - d[0], cell[1] - d[1])
            if near in self.stairs_cells or near in self.terrain_cells:
                continue
            rc = self._centre_pixel(grid, near)
            if rc is None or not np.isfinite(dist[rc]) or walled(near, cell):
                continue
            exits = [e for e in DIRECTIONS if e != (-d[0], -d[1])
                     and not walled(cell, (cell[0] + e[0], cell[1] + e[1]))]
            for e in exits:
                far = (cell[0] + e[0], cell[1] + e[1])
                if far in self.stairs_cells or far in self.terrain_cells:
                    continue
                if self._door_failures.get((TERRAIN, cell, d, e), 0) < \
                        p.cells.max_attempts:
                    out.append((d, e, rc))
        return out

    def _terrain_exit_goal(self, grid: Grid, cell: CellIndex
                           ) -> Optional[Goal]:
        """
        Return the way out of the terrain cell the robot stands in.

        After a curtain push (the cell behind a curtain is taken as
        terrain), or after a crossing stopped half-way. The route runs from
        the cell's centre to the centre of a neighbouring cell, through a
        side the map shows open. Preferred: straight on from the way in,
        then a side with something left to do beyond it, then any open
        side; back through the curtain only when nothing else is open.
        """
        p = self.params
        padded, free, occ = edge_padded(grid, p.thresholds)
        best = None
        for e in DIRECTIONS:
            far = (cell[0] + e[0], cell[1] + e[1])
            door = (TERRAIN, cell, (0, 0), e)
            if far in self.stairs_cells or far in self.terrain_cells or \
                    self._door_failures.get(door, 0) >= p.cells.max_attempts:
                continue
            curtain = tuple(sorted([cell, far])) in self.curtain_sides
            state = side_state(padded, free, occ, self.map_from_arena,
                               side_between(cell, far), p.walls)
            if curtain:
                cost = 3.0 * p.turn_penalty_m       # the way back: last
            elif state != OPEN:
                continue
            else:
                cost = 0.0 if e == self._terrain_way_in.get(cell) \
                    else p.turn_penalty_m
                if not self._left_beyond(grid, far, frozenset({cell})):
                    cost += p.turn_penalty_m
            if best is not None and cost >= best.cost_m:
                continue
            x, y = self._centre_map(cell)
            yaw = math.atan2(e[1], e[0]) + self.map_from_arena.yaw
            best = Goal(TERRAIN, x, y, yaw, cell, cost,
                        (self._centre_map(cell), self._centre_map(far)),
                        door)
        return best

    def _terrain_goal(self, grid: Grid, dist: np.ndarray) -> Optional[Goal]:
        """
        Return the cheapest terrain crossing worth making, or None.

        Worth making: the cell has not been crossed yet, or something is
        left to do beyond its exit. The goal is the line-up point (the
        centre of the cell before) facing the entry; route gives the points
        to walk: the line-up point, the terrain cell's centre if the exit
        is to the side, and the centre of the cell after. A turn costs
        turn_penalty_m; an exit with nothing left beyond it twice that, so
        a side exit with work beyond it wins over straight on into a cell
        with none.
        """
        p = self.params
        best = None
        for cell in sorted(self.terrain_cells):
            left = {}
            for d, e, rc in self._terrain_routes(grid, dist, cell):
                far = (cell[0] + e[0], cell[1] + e[1])
                if far not in left:
                    left[far] = self._left_beyond(grid, far,
                                                  frozenset({cell}))
                # Crossed already, or walked through before it was known
                # as terrain: not again for its own sake. (A flat cell
                # reported as terrain led the robot into a dead end and
                # held it there, integrated simulation 2026-11-25.)
                if (cell in self._terrain_done or cell in self.book.passed) \
                        and not left[far]:
                    continue
                cost = float(dist[rc]) * grid.resolution + \
                    (p.turn_penalty_m if e != d else 0.0) + \
                    (0.0 if left[far] else 2.0 * p.turn_penalty_m)
                if best is not None and cost >= best.cost_m:
                    continue
                gx, gy = grid.to_world(rc[0], rc[1])
                near = (cell[0] - d[0], cell[1] - d[1])
                route = [self._centre_map(near)]
                if e != d:
                    route.append(self._centre_map(cell))
                # A crossing that ends in a dead end stops short of its
                # centre like any other way into one.
                end = self._dead_end_point(far)
                route.append(self._centre_map(far) if end is None else
                             tuple(float(v) for v in
                                   self.map_from_arena.apply(*end)))
                yaw = math.atan2(d[1], d[0]) + self.map_from_arena.yaw
                best = Goal(TERRAIN, float(gx), float(gy), yaw, cell, cost,
                            tuple(route), (TERRAIN, cell, d, e))
        return best

    def _left_through_terrain(self, grid: Grid, cell: CellIndex,
                              came_from: CellIndex) -> bool:
        """
        Return whether anything is left beyond a terrain cell behind a curtain.

        The cell itself if it has not been crossed, or something beyond one
        of its other sides that the map shows open.
        """
        if cell not in self._terrain_done:
            return True
        p = self.params
        padded, free, occ = edge_padded(grid, p.thresholds)
        for e in DIRECTIONS:
            far = (cell[0] + e[0], cell[1] + e[1])
            if far == came_from or far in self.stairs_cells or \
                    far in self.terrain_cells:
                continue
            if side_state(padded, free, occ, self.map_from_arena,
                          side_between(cell, far), p.walls) == OPEN and \
                    self._left_beyond(grid, far, frozenset({cell})):
                return True
        return False

    def _curtain_goal(self, grid: Grid, dist: np.ndarray,
                      early: bool = False,
                      here: Optional[CellIndex] = None) -> Optional[Goal]:
        """
        Return the nearest curtain worth pushing through, or None.

        Only a side that the map shows as a wall: a curtain the lidar does
        not see is open floor to Nav2. Worth pushing: not pushed through
        yet (it scores by itself), or something is left to do beyond it.
        early: only from a passed cell into one not passed yet (the curtain
        competes with the cell goals instead of waiting for them). here
        (with early): only from that cell, the one the robot stands in,
        passed or not.
        """
        p = self.params
        padded, free, occ = edge_padded(grid, p.thresholds)
        best = None
        for side in sorted(self.curtain_sides):
            if side_state(padded, free, occ, self.map_from_arena,
                          side_between(*side), p.walls) != WALL:
                continue
            for near, far in (side, side[::-1]):
                if self._door_failures.get((CURTAIN, side, near), 0) >= \
                        p.cells.max_attempts:
                    continue
                if early and far in self.book.passed:
                    continue
                if early and (near != here if here is not None
                              else near not in self.book.passed):
                    continue
                rc = self._centre_pixel(grid, near)
                if rc is None or not np.isfinite(dist[rc]):
                    continue
                if side in self._curtains_done and not (
                        self._left_through_terrain(grid, far, near)
                        if far in self.terrain_cells
                        else self._left_beyond(grid, far)):
                    continue
                cost = float(dist[rc]) * grid.resolution
                if best is not None and cost >= best.cost_m:
                    continue
                gx, gy = grid.to_world(rc[0], rc[1])
                yaw = math.atan2(far[1] - near[1], far[0] - near[0]) + \
                    self.map_from_arena.yaw
                best = Goal(CURTAIN, float(gx), float(gy), yaw, near, cost,
                            (self._centre_map(near), self._centre_map(far)),
                            (CURTAIN, side, near))
        return best

    def terrain_crossed(self, idx: CellIndex) -> bool:
        """Return whether a terrain cell has been crossed."""
        return idx in self._terrain_done

    def retry_written_off(self) -> List[CellIndex]:
        """
        Clear the cells' failure counts; return the cells written off.

        The operator's start after exploration ended short (NextGoal
        OUTCOME_RETRY; owner, 2026-11-26): cells given up after failed goals
        become goals again, each with max_attempts new tries, and terrain
        crossings given up get theirs back too (2026-11-26: a failed
        crossing no longer pauses the run). Frontier, stairs and curtain
        failures are kept.
        """
        cells = sorted(self.book.blocked)
        self.book.blocked.clear()
        self.book.attempts.clear()
        for door in [d for d in self._door_failures if d[0] == TERRAIN]:
            del self._door_failures[door]
        return cells

    def unreached(self, x: float, y: float) -> List[Tuple[CellIndex, str]]:
        """
        Return the cells seen but not reached from (x, y), each with why.

        For the end of exploration: with none left it is complete, otherwise
        it ended short (2026-11-24, run 2: two empty cells had no point with
        the clearance and the run still said "complete"). A cell is seen
        when it can be reached from the robot's cell, cell by cell, through
        sides that do not read as a wall and are not an opening of the arena;
        the lab floor outside is therefore left out, and so is anything
        behind a wall with gaps. Stairs cells are passed through but never
        listed: cells beyond stairs not crossed are.
        """
        if self.model is None:
            return []
        p = self.params
        ax, ay = self.map_from_arena.inverse().apply(x, y)
        here = cell_of(float(ax), float(ay), p.cells.pitch)
        closed = set(self.model.exclusions()) - self._front_kept_open()
        seen, queue = {here}, [here]
        while queue:
            cell = queue.pop()
            for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nxt = (cell[0] + d[0], cell[1] + d[1])
                side = side_between(cell, nxt)
                if nxt in seen or side in closed or \
                        self.model.states.get(side, WALL) == WALL or \
                        not (self.book.is_cell(nxt)
                             or nxt in self.terrain_cells):
                    continue
                seen.add(nxt)
                queue.append(nxt)
        out = []
        for idx in sorted(seen):
            if idx in self.terrain_cells and idx not in self._terrain_done:
                out.append((idx, NOT_CROSSED))
            if not self.book.is_cell(idx) or not self.allowed(idx):
                continue
            final = idx == self.final_cell
            if self._final_done if final else idx in self.book.passed:
                continue
            if self.book.goals.get(idx) is None:
                out.append((idx, NO_ROOM))
            elif idx in self.book.blocked or (
                    final and self._final_failures >= p.cells.max_attempts):
                out.append((idx, GOAL_FAILED))
            else:
                out.append((idx, NO_PATH))
        return out

    def report(self, goal: Goal, outcome: str,
               pose: Optional[Point] = None) -> None:
        """
        Record the outcome of a goal sent earlier.

        pose: the robot's map position now, if known. A stairs goal that
        failed with the robot at its line-up point was refused by the
        crossing itself, not lost on the way there.
        """
        if goal is self._via_goal:
            # A turn on the way to stairs or a cell: not this cell's
            # outcome. If it failed, the target is approached directly from
            # then on.
            self._via_goal = None
            if outcome != REACHED:
                self._via_off.add(self._via_key)
            elif self.book.is_cell(goal.cell):
                self.book.passed.add(goal.cell)
            return
        if goal is self._back_goal:
            # Away from where a stairs approach stopped: its outcome says
            # nothing about the cell, and the stairs come next either way.
            self._back_goal = None
            if outcome == REACHED and self.book.is_cell(goal.cell):
                self.book.passed.add(goal.cell)
            return
        if outcome == REACHED:
            self._stairs_stopped_at = None      # the robot has moved on
        if goal.kind in (TERRAIN, CURTAIN):
            if outcome != REACHED:
                self._door_failures[goal.door] = \
                    self._door_failures.get(goal.door, 0) + 1
            elif goal.kind == TERRAIN:
                self._terrain_done.add(goal.door[1])
                self.book.passed.add(goal.door[1])
            else:
                self._curtains_done.add(goal.door[1])
                # Through the curtain: the robot now stands in the cell
                # behind it; straight on from there is the same direction.
                side, near = goal.door[1], goal.door[2]
                far = side[0] if side[1] == near else side[1]
                # Both cells count as explored: the push began at the
                # centre of the one and ended at the centre of the other
                # (and the robot is not sent straight back).
                for c in (near, far):
                    if self.book.is_cell(c):
                        self.book.passed.add(c)
                self._terrain_way_in[far] = (far[0] - near[0],
                                             far[1] - near[1])
            return
        if goal.kind == STAIRS:
            # REACHED: crossed. A failed crossing is not tried again by
            # itself (mission control stops for the operator).
            if outcome == REACHED:
                self._stairs_done.add(goal.cell)
            else:
                a = goal.yaw - self.map_from_arena.yaw
                key = (goal.cell, (int(round(math.cos(a))),
                                   int(round(math.sin(a)))))
                p = self.params
                near = pose is not None and math.hypot(
                    pose[0] - goal.x, pose[1] - goal.y) \
                    <= p.stairs_refused_within_m
                if near and p.stairs_refused_within_m > 0.0:
                    # Refused at the line-up point: not from this side.
                    self._stairs_failures[key] = p.cells.max_attempts
                    return
                if p.stairs_retry_from_cell and pose is not None:
                    self._stairs_stopped_at = (float(pose[0]), float(pose[1]))
                self._stairs_failures[key] = \
                    self._stairs_failures.get(key, 0) + 1
            return
        if goal.kind == FINAL:
            # The final cell may have been passed earlier, before it was
            # known to be the final cell; the run still ends in it.
            if outcome == REACHED:
                if self.book.is_cell(goal.cell):
                    self.book.passed.add(goal.cell)
                # The run ends in the middle of the cell, with all legs
                # inside (owner, 2026-11-25). A goal set while the cell was
                # hardly mapped (straight after the stairs) lies just inside
                # it: another follows, unless it would be no nearer.
                p = self.params
                ax, ay = self.map_from_arena.inverse().apply(goal.x, goal.y)
                cx, cy = self._final_target() if (
                    self.final_boundary is not None
                    and goal.cell == self.final_boundary[0]
                    and self.final_cell_override is None) else \
                    cell_centre(goal.cell, p.cells.pitch)
                off = math.hypot(float(ax) - cx, float(ay) - cy)
                nearer = self._final_off is None or \
                    off < self._final_off - 1e-6
                if 0.0 < p.final_centre_tol_m < off and nearer:
                    self._final_off = off
                else:
                    self._final_done = True
            else:
                self._final_failures += 1
            return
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
            if not self._ordinary(idx):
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
            if not self._ordinary(idx):
                continue
            # With prior walls the unseen part of the start cell is taken as
            # closed: a frontier there is the start-up scan's blind spot
            # behind the robot, not a way on.
            if self._priors and idx == self.start:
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
        return ~self._cell_mask(grid, self.allowed_cells)

    def _cell_mask(self, grid: Grid, cells) -> np.ndarray:
        """Mask of the pixels inside the given cells."""
        rows, cols = np.indices(grid.shape)
        mx = grid.origin_x + (cols + 0.5) * grid.resolution
        my = grid.origin_y + (rows + 0.5) * grid.resolution
        ax, ay = self.map_from_arena.inverse().apply(mx, my)
        pitch = self.params.cells.pitch
        ci = np.floor(ax / pitch + 0.5).astype(int)
        cj = np.floor(ay / pitch + 0.5).astype(int)
        inside = np.zeros(grid.shape, dtype=bool)
        for i, j in cells:
            inside |= (ci == i) & (cj == j)
        return inside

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
