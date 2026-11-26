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
    the one real tile was 12 to 32 degrees on its edges and at most
    5 degrees on flat floor. So the tilt decides (owner: "Use pitch data to
    help determine the correct terrain tiles"): a cell whose middle
    (radius_m of the centre) the robot has passed, and on which the body
    never stood raised over tilt_on_rad, is level floor. The tilt of
    climbing the next cell's tile belongs to that cell, not to the one the
    robot's centre is still in (note()).
    """

    def __init__(self, pitch_m: float, radius_m: float,
                 tilt_on_rad: float, body_half_m: float = 0.285) -> None:
        """Start with nothing seen."""
        self.pitch_m = pitch_m
        self.radius_m = radius_m
        self.tilt_on_rad = tilt_on_rad
        self.body_half_m = body_half_m
        self._max: dict = {}            # cell -> largest tilt given to it
        self._middle: set = set()       # cells whose middle was passed
        self._last: Optional[CellIndex] = None

    def _cell(self, x: float, y: float) -> CellIndex:
        return (int(math.floor(x / self.pitch_m + 0.5)),
                int(math.floor(y / self.pitch_m + 0.5)))

    def note(self, x: float, y: float, yaw: float = 0.0,
             nose_up_rad: float = 0.0, nose_down_rad: float = 0.0,
             roll_rad: float = 0.0) -> Optional[CellIndex]:
        """
        Take the arena pose and the largest tilts since the last call.

        A tilt belongs to the cell under the raised end of the body: nose
        up, the front feet stand higher, so the cell under the front
        (body_half_m ahead of the centre); nose down, the cell under the
        rear; roll, the cell of the centre. Run69, 2026-11-27: the tile in
        (1, -1) is flat on top (5 to 7 degrees with the robot in its
        middle, 16 to 20 degrees nose up while climbing onto it), and
        tilt read in the middle alone called it level. Pitch sign as on the
        robot (checked on run69): negative is nose up; the node passes
        magnitudes.

        Returns the cell the robot has just left, if it has left one.
        """
        cell = self._cell(x, y)
        if math.hypot(x - cell[0] * self.pitch_m,
                      y - cell[1] * self.pitch_m) <= self.radius_m:
            self._middle.add(cell)
        dx = self.body_half_m * math.cos(yaw)
        dy = self.body_half_m * math.sin(yaw)
        for c, tilt in ((self._cell(x + dx, y + dy), nose_up_rad),
                        (self._cell(x - dx, y - dy), nose_down_rad),
                        (cell, roll_rad)):
            self._max[c] = max(self._max.get(c, 0.0), abs(tilt))
        left = self._last if self._last not in (None, cell) else None
        self._last = cell
        return left

    def tilted(self, cell: CellIndex) -> bool:
        """Return whether the body stood raised on the cell."""
        return self._max.get(tuple(cell), 0.0) >= self.tilt_on_rad

    def level(self, cell: CellIndex) -> bool:
        """Return whether the cell's middle was passed and no tilt was its."""
        return tuple(cell) in self._middle and not self.tilted(cell)
