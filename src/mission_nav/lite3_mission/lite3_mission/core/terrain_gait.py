"""
Which gait the robot should walk in, with terrain cells driven through.

ROS-free. Owner, 2026-11-26 (run10: eight terrain cells closed to Nav2 left
nothing reachable): a terrain cell is a cell like any other for goals and
paths. Mission control switches to the terrain gait in the cell before one,
and back to the ordinary gait only once the robot is off the tile: clear of
every terrain cell, come down again (it tilted up, then down, then stayed
level) and standing in a cell without props, where there is room for the
ordinary gait to turn.

The tilt is read as episodes, as the terrain crossing does (run11: 22 to
32 degrees on a tile's edges, 4 to 5 degrees on top, at most 5 degrees on
flat floor): over tilt_on_rad and then under tilt_off_rad is one episode.
Climbing onto a tile is one, coming down the next, so an odd count means
the robot is up. A long level walk (flat_reset_m, more than a tile is long)
means floor whatever the count says.
"""

from dataclasses import dataclass
import math
from typing import Iterable, Optional, Sequence, Tuple

import numpy as np

from lite3_mission.core.grid import Grid, GridThresholds, Transform2D

CellIndex = Tuple[int, int]
Point = Tuple[float, float]

NORMAL, TERRAIN = 'normal', 'terrain'


def cell_of(x: float, y: float, pitch_m: float) -> CellIndex:
    """Return the arena cell of an arena point."""
    return (int(math.floor(x / pitch_m + 0.5)),
            int(math.floor(y / pitch_m + 0.5)))


def distance_to_cell(x: float, y: float, cell: CellIndex,
                     pitch_m: float) -> float:
    """Return the distance from an arena point to a cell's square (0 inside)."""
    dx = max(abs(x - cell[0] * pitch_m) - pitch_m / 2.0, 0.0)
    dy = max(abs(y - cell[1] * pitch_m) - pitch_m / 2.0, 0.0)
    return math.hypot(dx, dy)


def clear_of(x: float, y: float, cells: Iterable[CellIndex], pitch_m: float,
             clear_m: float) -> bool:
    """Return whether an arena point is at least clear_m from every cell."""
    return all(distance_to_cell(x, y, c, pitch_m) >= clear_m for c in cells)


def terrain_ahead(path: Sequence[Point], robot: Point,
                  cells: Iterable[CellIndex], pitch_m: float,
                  ahead_m: float) -> Optional[CellIndex]:
    """
    Return the first terrain cell the path enters within ahead_m, or None.

    path: arena points the robot is about to follow (Nav2's plan, or the
    robot and its goal). It is followed from its point nearest the robot,
    since the robot has moved since the plan was made.
    """
    cells = set(cells)
    if not cells or not path:
        return None
    start = min(range(len(path)), key=lambda k: math.hypot(
        path[k][0] - robot[0], path[k][1] - robot[1]))
    # Sampled finely enough that no cell corner is stepped over.
    step = pitch_m / 10.0
    gone = 0.0
    px, py = robot
    for qx, qy in path[start:]:
        leg = math.hypot(qx - px, qy - py)
        n = max(1, int(math.ceil(leg / step)))
        for k in range(1, n + 1):
            f = k / n
            if gone + f * leg > ahead_m:
                return None
            cell = cell_of(px + f * (qx - px), py + f * (qy - py), pitch_m)
            if cell in cells:
                return cell
        gone += leg
        px, py = qx, qy
    return None


def props_area_m2(grid: Grid, th: GridThresholds, map_from_arena: Transform2D,
                  cell: CellIndex, pitch_m: float, inset_m: float) -> float:
    """
    Return the occupied area inside a cell, away from its sides.

    The cell's walls lie on its sides (5 to 10 cm thick in the map); what
    is occupied more than inset_m inside them is a prop standing in the
    cell.
    """
    half = pitch_m / 2.0 - inset_m
    if half <= 0.0:
        return 0.0
    rows, cols = np.indices(grid.shape)
    mx, my = grid.to_world(rows, cols)
    ax, ay = map_from_arena.inverse().apply(mx, my)
    inside = (np.abs(ax - cell[0] * pitch_m) <= half) & \
        (np.abs(ay - cell[1] * pitch_m) <= half)
    return float((grid.occupied(th) & inside).sum()) * grid.resolution ** 2


class TiltTrack:
    """Follows whether the robot is up on a tile, from tilt and travel."""

    def __init__(self, tilt_on_rad: float, tilt_off_rad: float,
                 flat_reset_m: float) -> None:
        """Start level on the floor."""
        self.tilt_on_rad = tilt_on_rad
        self.tilt_off_rad = tilt_off_rad
        self.flat_reset_m = flat_reset_m
        self.reset()

    def reset(self) -> None:
        """Take the robot as standing level on the floor."""
        self.tilted = False
        self.episodes = 0
        self.level_m = 0.0              # travelled since last tilted
        self._last: Optional[Point] = None

    def note(self, x: float, y: float, tilt_rad: float) -> None:
        """Take the position and the largest tilt since the last call."""
        moved = 0.0 if self._last is None else math.hypot(
            x - self._last[0], y - self._last[1])
        self._last = (x, y)
        tilt = abs(tilt_rad)
        if self.tilted:
            if tilt < self.tilt_off_rad:
                self.tilted = False
                self.episodes += 1
                self.level_m = 0.0
            return
        if tilt > self.tilt_on_rad:
            self.tilted = True
            return
        self.level_m += moved
        if self.episodes and self.level_m >= self.flat_reset_m:
            self.episodes = 0           # floor, whatever was counted

    @property
    def up(self) -> bool:
        """Return whether the robot is tilted, or has climbed and not come down."""
        return self.tilted or self.episodes % 2 == 1


@dataclass(frozen=True)
class GaitParams:
    """Gait choice parameters (all from config)."""

    pitch_m: float
    ahead_m: float                  # terrain gait this far before a terrain cell
    clear_m: float                  # ordinary gait only this far from every one
    level_m: float                  # and after this much level travel once down
    props_min_m2: float             # occupied area that makes a cell cramped


@dataclass(frozen=True)
class GaitView:
    """What the gait choice looks at, one tick."""

    in_terrain_gait: bool
    robot: Point                            # arena
    terrain_cells: frozenset
    ahead: Optional[CellIndex]              # terrain cell on the way, if any
    up: bool                                # TiltTrack.up
    climbed: bool                           # TiltTrack.episodes > 0
    level_m: float                          # TiltTrack.level_m
    props_m2: float = 0.0                   # in the robot's cell


def choose_gait(p: GaitParams, v: GaitView) -> Tuple[str, str]:
    """Return the gait the robot should be in (NORMAL or TERRAIN) and why."""
    here = cell_of(v.robot[0], v.robot[1], p.pitch_m)
    if here in v.terrain_cells:
        return TERRAIN, f'in the terrain cell {here}'
    if v.ahead is not None:
        return TERRAIN, f'terrain cell {v.ahead} ahead'
    if not v.in_terrain_gait:
        return NORMAL, ''
    if not clear_of(v.robot[0], v.robot[1], v.terrain_cells, p.pitch_m,
                    p.clear_m):
        return TERRAIN, 'not clear of the terrain cell yet'
    if v.up:
        return TERRAIN, 'still up on a tile (tilt)'
    if v.climbed and v.level_m < p.level_m:
        return TERRAIN, 'just come down'
    if v.props_m2 >= p.props_min_m2:
        return TERRAIN, f'props in cell {here}'
    return NORMAL, 'off the terrain, level, no props in this cell'
