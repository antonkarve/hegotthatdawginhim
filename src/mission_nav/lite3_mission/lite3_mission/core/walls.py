"""
Cell-side wall model and outer-opening detection (P3-D4).

ROS-free. Each side of each grid position near the start is read from the
map as WALL, OPEN or UNKNOWN. The final cell's wall facing the drone target
is not installed (booklet p. 8), so the outer wall has one opening.

- A side is a suspected opening if it is OPEN, a wall continues from both
  of its end posts (one of the other three sides meeting at each post is a
  WALL: the outer wall goes on straight or turns a corner), and the next
  clear_depth_cells positions straight beyond it are observed and have no
  WALL side (open lab floor). Exploration treats every
  suspected opening as a virtual wall, so it never sends the robot out.
- A suspected opening is confirmed if closing it alone leaves the start in
  a region of at most max_arena_cells positions while the other side is
  larger or reaches the edge of the search window, with UNKNOWN sides
  counted as passable (so every other way out is a known wall). Size, not
  enclosure, separates arena from outside, because the lab around the arena
  has walls too. The outermost such cut (largest start region) is the
  opening; its start region is the arena and the cell inside it is the
  detected final cell. Every suspected opening stays excluded even after a
  confirmation, since a wrong confirmation must never open a way out.
- The arena's shape, when it is known (booklet v6.3, section H: a 3 x 5
  block of cells plus the final cell outside it), gives the final cell
  whichever of its walls is missing: a block of that size around the start
  fits if its boundary is WALL except for exactly one OPEN side, the
  doorway, with at most block_max_unknown sides UNKNOWN. If exactly one
  block fits, the position beyond its doorway is the final cell, and the
  final cell's other three sides are excluded like suspected openings, so
  the robot cannot leave through the missing one. This takes precedence
  over the opening found above.
- The same shape removes false suspicions. Two wall-less cells in a row
  inside the arena look like open lab floor to the first rule, which would
  close the doorway of a cell beside them. A block is still possible while
  at most one of its boundary sides is OPEN and at most one passed cell
  lies outside it. A suspected opening is kept only if, for some possible
  block, it is an outer side of the position beyond that block's doorway
  (its one OPEN boundary side, or any UNKNOWN one while none is OPEN).
  If no block is possible the arena does not have the configured shape,
  and every suspicion is kept.
"""

from collections import deque
from dataclasses import dataclass, field
from typing import Dict, FrozenSet, List, Optional, Set, Tuple

import numpy as np

from lite3_mission.core.cells import (
    CellIndex, SideKey, side_between, side_cells, side_segment, sides_of)
from lite3_mission.core.grid import Grid, GridThresholds, Transform2D

WALL, OPEN, UNKNOWN = 'wall', 'open', 'unknown'


@dataclass(frozen=True)
class WallParams:
    """Side classification and opening detection parameters."""

    pitch: float
    band_m: float               # half-width of the band read across a side
    end_margin_m: float         # ignore this much at each end (posts)
    wall_min_frac: float        # share of along-samples occupied for WALL
    open_min_frac: float        # share of along-samples clear for OPEN
    window_cells: int           # search window half-size around the start
    clear_depth_cells: int      # wall-free positions needed beyond an opening
    max_arena_cells: int        # largest region accepted as the arena
    block_short_cells: int = 0  # known arena block, e.g. 3 x 5; 0: not used
    block_long_cells: int = 0
    block_max_unknown: int = 0  # boundary sides that may still be UNKNOWN


@dataclass
class WallModel:
    """Result of one analysis."""

    states: Dict[SideKey, str]
    suspected: List[SideKey] = field(default_factory=list)
    opening: Optional[SideKey] = None
    final_cell: Optional[CellIndex] = None
    arena: Optional[Set[CellIndex]] = None
    block: Optional[Set[CellIndex]] = None      # arena block found by shape
    door: Optional[SideKey] = None              # its doorway to the final cell

    def exclusions(self) -> List[SideKey]:
        """Return the sides exploration must treat as walls."""
        out = list(self.suspected)
        if self.door is not None:
            out += [s for s in sides_of(self.final_cell)
                    if s != self.door and s not in out]
        return out


def window_positions(start: CellIndex, n: int) -> List[CellIndex]:
    """Grid positions within n cells of the start (Chebyshev)."""
    return [(start[0] + di, start[1] + dj)
            for di in range(-n, n + 1) for dj in range(-n, n + 1)]


def side_state(grid: Grid, free: np.ndarray, occ: np.ndarray,
               map_from_arena: Transform2D, key: SideKey,
               p: WallParams) -> str:
    """Classify one side from the map."""
    (x1, y1), (x2, y2) = side_segment(key, p.pitch)
    length = p.pitch - 2.0 * p.end_margin_m
    n_along = max(2, int(round(length / grid.resolution)) + 1)
    # Half-pixel spacing across, so a one-pixel wall is never stepped over.
    n_across = max(1, int(round(4.0 * p.band_m / grid.resolution)) + 1)
    along = np.linspace(p.end_margin_m, p.pitch - p.end_margin_m, n_along)
    across = np.linspace(-p.band_m, p.band_m, n_across)
    t, s = np.meshgrid(along, across, indexing='ij')
    if key[0] == 'v':
        ax, ay = x1 + s, y1 + t
    else:
        ax, ay = x1 + t, y1 + s
    mx, my = map_from_arena.apply(ax, ay)
    is_occ = grid.sample(occ, mx, my).any(axis=1)
    is_free = grid.sample(free, mx, my).all(axis=1)
    if np.mean(is_occ) >= p.wall_min_frac:
        return WALL
    if np.mean(is_free) >= p.open_min_frac:
        return OPEN
    return UNKNOWN


def edge_padded(grid: Grid, th: GridThresholds) -> Tuple[Grid, np.ndarray,
                                                         np.ndarray]:
    """
    Return the grid padded by one pixel, with its free and occupied masks.

    slam_toolbox leaves out the row of hits at the map's outer edge, so a
    wall nothing is seen beyond (an outer arena wall) can be missing. A free
    pixel on the map edge means a ray ended right there, so the pixel just
    outside it counts as occupied.
    """
    h, w = grid.shape
    data = np.full((h + 2, w + 2), -1, dtype=np.int8)
    data[1:-1, 1:-1] = grid.data
    free = grid.free(th)
    occ_val = np.int8(100)
    data[0, 1:-1][free[0, :]] = occ_val
    data[-1, 1:-1][free[-1, :]] = occ_val
    data[1:-1, 0][free[:, 0]] = occ_val
    data[1:-1, -1][free[:, -1]] = occ_val
    padded = Grid(data, grid.resolution, grid.origin_x - grid.resolution,
                  grid.origin_y - grid.resolution)
    return padded, padded.free(th), padded.occupied(th)


def read_sides(grid: Grid, th: GridThresholds, map_from_arena: Transform2D,
               p: WallParams, start: CellIndex = (0, 0)) -> Dict[SideKey, str]:
    """Classify every side of every position in the window."""
    grid, free, occ = edge_padded(grid, th)
    keys = {s for c in window_positions(start, p.window_cells + 1)
            for s in sides_of(c)}
    return {k: side_state(grid, free, occ, map_from_arena, k, p)
            for k in keys}


def _n_walls(states: Dict[SideKey, str], c: CellIndex) -> int:
    return sum(states.get(s) == WALL for s in sides_of(c))


def _post_sides(a: int, b: int) -> List[SideKey]:
    """Return the four sides meeting at the post ((a+0.5)p, (b+0.5)p)."""
    return [('v', a, b), ('v', a, b + 1), ('h', a, b), ('h', a + 1, b)]


def _end_posts(key: SideKey) -> List[Tuple[int, int]]:
    axis, i, j = key
    return [(i, j - 1), (i, j)] if axis == 'v' else [(i - 1, j), (i, j)]


def _wall_at_both_ends(states: Dict[SideKey, str], key: SideKey) -> bool:
    return all(any(states.get(s) == WALL for s in _post_sides(*post)
                   if s != key) for post in _end_posts(key))


def _suspected(states: Dict[SideKey, str], observed: Set[CellIndex],
               p: WallParams) -> List[SideKey]:
    out = []
    for key, st in states.items():
        if st != OPEN:
            continue
        if not _wall_at_both_ends(states, key):
            continue
        a, b = side_cells(key)
        for inner, outer in ((a, b), (b, a)):
            d = (outer[0] - inner[0], outer[1] - inner[1])
            beyond = [(outer[0] + k * d[0], outer[1] + k * d[1])
                      for k in range(p.clear_depth_cells)]
            if all(c in observed and _n_walls(states, c) == 0
                   for c in beyond):
                out.append(key)
                break
    return sorted(out)


def _region(states: Dict[SideKey, str], seed: CellIndex, origin: CellIndex,
            n: int, closed: Optional[SideKey]
            ) -> Tuple[Set[CellIndex], bool]:
    """Return positions reachable from seed via non-WALL sides, and border hit."""
    seen = {seed}
    queue = deque([seed])
    border = False
    while queue:
        c = queue.popleft()
        if max(abs(c[0] - origin[0]), abs(c[1] - origin[1])) >= n:
            border = True
            continue
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (c[0] + d[0], c[1] + d[1])
            if nb in seen:
                continue
            key = side_between(c, nb)
            if key == closed or states.get(key, UNKNOWN) == WALL:
                continue
            seen.add(nb)
            queue.append(nb)
    return seen, border


def block_candidates(start: CellIndex, short: int,
                     long: int) -> List[Set[CellIndex]]:
    """Return every short x long block, either way round, holding start."""
    out = []
    for ni, nj in sorted({(short, long), (long, short)}):
        for oi in range(ni):
            for oj in range(nj):
                i0, j0 = start[0] - oi, start[1] - oj
                out.append({(i0 + a, j0 + b)
                            for a in range(ni) for b in range(nj)})
    return out


def find_block(states: Dict[SideKey, str], start: CellIndex, p: WallParams
               ) -> Optional[Tuple[Set[CellIndex], SideKey, CellIndex]]:
    """
    Return (block, doorway side, final cell) for the one block that fits.

    None if no block fits, if several do, or if the shape is not configured.
    """
    if p.block_short_cells <= 0 or p.block_long_cells <= 0:
        return None
    fits = []
    for block in block_candidates(start, p.block_short_cells,
                                  p.block_long_cells):
        doors, unknown = [], 0
        for side, beyond in _boundary(block):
            st = states.get(side, UNKNOWN)
            if st == OPEN:
                doors.append((side, beyond))
            elif st != WALL:
                unknown += 1
        if len(doors) == 1 and unknown <= p.block_max_unknown:
            fits.append((block, doors[0][0], doors[0][1]))
    return fits[0] if len(fits) == 1 else None


def _boundary(block: Set[CellIndex]):
    """Yield (side, position outside) around a block."""
    for c in sorted(block):
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (c[0] + d[0], c[1] + d[1])
            if nb not in block:
                yield side_between(c, nb), nb


def possible_final_sides(states: Dict[SideKey, str], start: CellIndex,
                         p: WallParams, passed: Set[CellIndex]
                         ) -> Optional[Set[SideKey]]:
    """
    Return the sides that may still be the final cell's missing wall.

    None if the shape is not configured or no block is possible any more.
    """
    if p.block_short_cells <= 0 or p.block_long_cells <= 0:
        return None
    out: Set[SideKey] = set()
    any_possible = False
    for block in block_candidates(start, p.block_short_cells,
                                  p.block_long_cells):
        if len(passed - block) > 1:
            continue
        sides = list(_boundary(block))
        doors = [(s, c) for s, c in sides if states.get(s, UNKNOWN) == OPEN]
        if len(doors) > 1:
            continue
        any_possible = True
        if not doors:
            doors = [(s, c) for s, c in sides
                     if states.get(s, UNKNOWN) == UNKNOWN]
        for door, beyond in doors:
            out.update(s for s in sides_of(beyond) if s != door)
    return out if any_possible else None


def analyse(states: Dict[SideKey, str], observed: Set[CellIndex],
            p: WallParams, start: CellIndex = (0, 0),
            passed: Optional[Set[CellIndex]] = None,
            keep_open: FrozenSet[SideKey] = frozenset()) -> WallModel:
    """
    Find suspected and confirmed openings, the arena and the final cell.

    keep_open: sides never taken as a suspected opening (the side ahead of
    the start cell, which the operator places facing an opening).
    """
    model = WallModel(states, [s for s in _suspected(states, observed, p)
                               if s not in keep_open])
    possible = possible_final_sides(states, start, p, passed or set())
    if possible is not None:
        model.suspected = [s for s in model.suspected if s in possible]
    best = None
    n = p.window_cells
    # While the arena can still be the configured block, a region smaller
    # than the block is a pocket inside it, not the arena (competition
    # simulation, 2026-11-26: with the start cell's prior walls, (0, 0) and
    # (1, 0) closed early, and the doorway of (1, 0) onto the open floor of
    # (1, 1) made (1, 0) the final cell). Arenas of another shape keep the
    # opening rule as it was.
    least = p.block_short_cells * p.block_long_cells \
        if possible is not None else 0
    for key in model.suspected:
        region, border = _region(states, start, start, n, key)
        a, b = side_cells(key)
        if border or (a in region) == (b in region):
            continue
        if len(region) > p.max_arena_cells or len(region) < least:
            continue
        other, other_border = _region(
            states, b if a in region else a, start, n, key)
        if not other_border and len(other) <= p.max_arena_cells:
            continue
        if best is None or len(region) > len(best[1]):
            best = (key, region)
    if best is not None:
        key, region = best
        a, b = side_cells(key)
        model.opening = key
        model.arena = region
        model.final_cell = a if a in region else b
    found = find_block(states, start, p)
    if found is not None:
        model.block, model.door, model.final_cell = found
        model.arena = model.block | {model.final_cell}
    return model
