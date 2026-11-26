"""
Cells the robot has walked in its ordinary gait: not terrain. ROS-free.

Run9, 2026-11-26: perception reported uneven terrain for the start cell,
which the robot had just walked on flat floor; the cell was closed and the
robot crossed it in the terrain gait, into a wall. Owner, 2026-11-26:
"Ignore terrain hints for any cell the robot has already passed in the
normal gait, with the start cell always exempt."

A cell counts as walked once the robot has been within radius_m of its
centre while Nav2 was driving it in the ordinary gait. The start cell
counts from the beginning: the robot is placed on it, on flat floor.
"""

import math
from typing import Optional, Set, Tuple

CellIndex = Tuple[int, int]


class WalkedCells:
    """Cells that a terrain hint may no longer close."""

    def __init__(self, pitch_m: float, radius_m: float,
                 start: CellIndex = (0, 0)) -> None:
        """Start with the start cell alone."""
        self.pitch_m = pitch_m
        self.radius_m = radius_m
        self.start = start
        self._cells: Set[CellIndex] = set()

    def note(self, x: float, y: float, ordinary_gait: bool
             ) -> Optional[CellIndex]:
        """
        Take the robot's arena position; return a cell newly walked.

        Positions while a behaviour drives (terrain gait, curtain, stairs)
        or the remote does are passed with ordinary_gait false and ignored.
        """
        if not ordinary_gait:
            return None
        cell = (int(math.floor(x / self.pitch_m + 0.5)),
                int(math.floor(y / self.pitch_m + 0.5)))
        if cell in self or math.hypot(x - cell[0] * self.pitch_m,
                                      y - cell[1] * self.pitch_m) > \
                self.radius_m:
            return None
        self._cells.add(cell)
        return cell

    def add(self, cell: CellIndex) -> None:
        """Take a cell as walked (crossed level in any gait)."""
        self._cells.add(tuple(cell))

    def __contains__(self, cell: CellIndex) -> bool:
        """Return whether the cell is the start cell or was walked."""
        return tuple(cell) == self.start or tuple(cell) in self._cells


class LevelCrossings:
    """
    Tell a cell crossed level from a tile, by the tilt in its middle.

    Run10 and run11, 2026-11-26: every terrain hint that could be checked
    was wrong at confidences from 0.59 to 0.92, while the robot's tilt on
    the one real tile was 12 to 32 degrees over the whole cell and at most
    5 degrees on flat floor. So the tilt decides (owner: "Use pitch data to
    help determine the correct terrain tiles"): a cell whose middle
    (radius_m of the centre) the robot has passed without tilting over
    tilt_on_rad is level floor. Tilt near a cell's edge is not counted: the
    front legs climb the next cell's tile from there.
    """

    def __init__(self, pitch_m: float, radius_m: float,
                 tilt_on_rad: float) -> None:
        """Start with nothing seen."""
        self.pitch_m = pitch_m
        self.radius_m = radius_m
        self.tilt_on_rad = tilt_on_rad
        self._max: dict = {}            # cell -> largest tilt in its middle
        self._last: Optional[CellIndex] = None

    def note(self, x: float, y: float, tilt_rad: float
             ) -> Optional[CellIndex]:
        """
        Take the arena position and the largest tilt since the last call.

        Returns the cell the robot has just left, if it has left one.
        """
        cell = (int(math.floor(x / self.pitch_m + 0.5)),
                int(math.floor(y / self.pitch_m + 0.5)))
        if math.hypot(x - cell[0] * self.pitch_m,
                      y - cell[1] * self.pitch_m) <= self.radius_m:
            self._max[cell] = max(self._max.get(cell, 0.0), abs(tilt_rad))
        left = self._last if self._last not in (None, cell) else None
        self._last = cell
        return left

    def tilted(self, cell: CellIndex) -> bool:
        """Return whether the robot tilted in the cell's middle."""
        return self._max.get(tuple(cell), 0.0) >= self.tilt_on_rad

    def level(self, cell: CellIndex) -> bool:
        """Return whether the cell's middle was passed without tilting."""
        return tuple(cell) in self._max and \
            self._max[tuple(cell)] < self.tilt_on_rad
