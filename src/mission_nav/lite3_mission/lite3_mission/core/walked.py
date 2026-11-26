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

    def __contains__(self, cell: CellIndex) -> bool:
        """Return whether the cell is the start cell or was walked."""
        return tuple(cell) == self.start or tuple(cell) in self._cells
