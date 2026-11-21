"""
When a cell is queried (spec 10.1).

ROS-free. update() is fed the robot's arena position at pose_rate_hz. A
pass lasts while base_link is inside one cell and at least
query_min_inside_m from each of its boundaries. Each pass queries its cell
at most once, at the first of:
  - near the centre: within query_centre_radius_m; frames from now;
  - closest approach: the pass ends, or the distance to the centre grows
    query_retreat_m past its minimum; frames from the minimum.
A pass queries only if fewer than max_queries_per_cell requests were sent
for the cell, it is the cell's first pass or the cell is unresolved, and
the mission state allows queries at the frame time.
"""

import math
from dataclasses import dataclass
from typing import Callable, Dict, Optional, Tuple

Cell = Tuple[int, int]


@dataclass(frozen=True)
class Query:
    """A decision to query a cell with frames from time t."""

    cell: Cell
    t: float
    reason: str               # centre | closest
    pass_id: int
    distance_m: float


@dataclass
class _Pass:
    pass_id: int
    cell: Cell
    min_d: float
    t_min: float
    done: bool = False


class CellTrigger:
    """Pass tracking and the query decision."""

    def __init__(self, pitch: float, centre_radius_m: float,
                 min_inside_m: float, retreat_m: float,
                 max_queries_per_cell: int) -> None:
        """Set the geometry and limits."""
        self.pitch = pitch
        self.radius = centre_radius_m
        self.half_inner = pitch / 2.0 - min_inside_m
        self.retreat = retreat_m
        self.max_queries = max_queries_per_cell
        self.queries: Dict[Cell, int] = {}
        self.passes: Dict[Cell, int] = {}
        self._pass: Optional[_Pass] = None
        self._next_id = 1

    @property
    def current(self) -> Optional[Tuple[Cell, int]]:
        """(cell, pass id) of the pass in progress, or None."""
        return None if self._pass is None else (self._pass.cell,
                                                self._pass.pass_id)

    def abandon(self) -> None:
        """Drop the pass in progress without a query (pose not trusted)."""
        self._pass = None

    def _inner(self, x: float, y: float) -> Optional[Cell]:
        cell = (int(round(x / self.pitch)), int(round(y / self.pitch)))
        dx = abs(x - cell[0] * self.pitch)
        dy = abs(y - cell[1] * self.pitch)
        if dx <= self.half_inner and dy <= self.half_inner:
            return cell
        return None

    def _eligible(self, p: _Pass, resolved: Callable[[Cell], bool],
                  allowed: Callable[[float], bool], t: float) -> bool:
        if self.queries.get(p.cell, 0) >= self.max_queries:
            return False
        first_pass = self.passes.get(p.cell, 0) == 1
        if not first_pass and resolved(p.cell):
            return False
        return allowed(t)

    def _fire(self, p: _Pass, t: float, reason: str, d: float,
              resolved, allowed) -> Optional[Query]:
        p.done = True
        if not self._eligible(p, resolved, allowed, t):
            return None
        self.queries[p.cell] = self.queries.get(p.cell, 0) + 1
        return Query(p.cell, t, reason, p.pass_id, d)

    def update(self, t: float, x: float, y: float,
               resolved: Callable[[Cell], bool] = lambda c: False,
               allowed: Callable[[float], bool] = lambda t: True
               ) -> Optional[Query]:
        """
        Feed one pose; return a Query if the cell is to be queried now.

        resolved(cell): whether the cell's scene is resolved; allowed(t):
        whether the mission state allows queries with frames from time t.
        """
        cell = self._inner(x, y)
        p = self._pass
        out = None
        if p is not None and cell != p.cell:
            if not p.done:
                out = self._fire(p, p.t_min, 'closest', p.min_d, resolved,
                                 allowed)
            self._pass = p = None
        if cell is None:
            return out
        d = math.hypot(x - cell[0] * self.pitch, y - cell[1] * self.pitch)
        if p is None:
            p = self._pass = _Pass(self._next_id, cell, d, t)
            self._next_id += 1
            self.passes[cell] = self.passes.get(cell, 0) + 1
        elif d < p.min_d:
            p.min_d, p.t_min = d, t
        if p.done or out is not None:
            return out
        if d <= self.radius:
            return self._fire(p, t, 'centre', d, resolved, allowed)
        if d >= p.min_d + self.retreat:
            return self._fire(p, p.t_min, 'closest', p.min_d, resolved,
                              allowed)
        return None
