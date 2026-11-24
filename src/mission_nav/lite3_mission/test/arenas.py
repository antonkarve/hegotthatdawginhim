"""
Synthetic cell arenas for the P3 tests (not collected by pytest).

An arena is a set of 1.02 m cells with walls on every side between a cell and
a non-cell (the outer wall), minus one outer opening, plus listed interior
walls and props. It renders to an occupancy grid in a world frame, where the
arena frame sits at `arena_in_world` (the start pose).
"""

from dataclasses import dataclass, field
import math
import os
from typing import Dict, FrozenSet, Set, Tuple

import numpy as np

from lite3_mission.core.cells import side_cells, side_segment, sides_of
from lite3_mission.core.grid import Grid, Transform2D

PITCH = 1.02
FREE, OCC, UNKNOWN = 0, 100, -1


@dataclass
class ArenaSpec:
    """Cells, walls, opening and props of one arena."""

    cells: FrozenSet[Tuple[int, int]]
    opening: Tuple[str, int, int]               # outer side left open
    interior_walls: Set[Tuple[str, int, int]] = field(default_factory=set)
    props: Dict[Tuple[int, int], float] = field(default_factory=dict)
    pitch: float = PITCH

    def outer_sides(self) -> Set[Tuple[str, int, int]]:
        """Sides between a cell and a non-cell."""
        out = set()
        for c in self.cells:
            for s in sides_of(c):
                a, b = side_cells(s)
                if (a in self.cells) != (b in self.cells):
                    out.add(s)
        return out

    def walls(self) -> Set[Tuple[str, int, int]]:
        """Every side with a wall."""
        return (self.outer_sides() - {self.opening}) | self.interior_walls

    def final_cell(self) -> Tuple[int, int]:
        """Return the cell inside the opening."""
        a, b = side_cells(self.opening)
        return a if a in self.cells else b


def rect(nx: int, ny: int, x0: int = 0, y0: int = 0):
    """Cells of an nx by ny block starting at (x0, y0)."""
    return frozenset((x0 + i, y0 + j) for i in range(nx) for j in range(ny))


def render(spec: ArenaSpec, resolution: float = 0.05, margin_m: float = 3.0,
           wall_thickness_m: float = 0.04,
           arena_in_world: Transform2D = Transform2D(),
           lab_wall: bool = True) -> Grid:
    """Fully known occupancy grid: arena walls, props, free lab floor."""
    p = spec.pitch
    xs = [i for i, _ in spec.cells]
    ys = [j for _, j in spec.cells]
    corners_a = [((min(xs) - 0.5) * p - margin_m, (min(ys) - 0.5) * p
                  - margin_m), ((max(xs) + 0.5) * p + margin_m,
                                (max(ys) + 0.5) * p + margin_m)]
    cx = [corners_a[0][0], corners_a[1][0]]
    cy = [corners_a[0][1], corners_a[1][1]]
    wx, wy = arena_in_world.apply(
        np.array([cx[0], cx[1], cx[0], cx[1]]),
        np.array([cy[0], cy[0], cy[1], cy[1]]))
    ox, oy = float(wx.min()), float(wy.min())
    w = int(math.ceil((wx.max() - ox) / resolution))
    h = int(math.ceil((wy.max() - oy) / resolution))
    grid = Grid(np.full((h, w), FREE, dtype=np.int8), resolution, ox, oy)
    rows, cols = np.mgrid[0:h, 0:w]
    px, py = grid.to_world(rows, cols)
    ax, ay = arena_in_world.inverse().apply(px, py)
    occ = np.zeros((h, w), dtype=bool)
    t = max(wall_thickness_m / 2.0, 0.6 * resolution)
    for s in spec.walls():
        (x1, y1), (x2, y2) = side_segment(s, p)
        occ |= ((ax >= min(x1, x2) - t) & (ax <= max(x1, x2) + t)
                & (ay >= min(y1, y2) - t) & (ay <= max(y1, y2) + t))
    for (i, j), half in spec.props.items():
        occ |= (np.abs(ax - i * p) <= half) & (np.abs(ay - j * p) <= half)
    if lab_wall:
        occ[[0, -1], :] = True
        occ[:, [0, -1]] = True
    grid.data[occ] = OCC
    return grid


def hide(grid: Grid, keep_known: np.ndarray) -> Grid:
    """Copy of the grid with every pixel outside keep_known set unknown."""
    data = grid.data.copy()
    data[~keep_known] = UNKNOWN
    return Grid(data, grid.resolution, grid.origin_x, grid.origin_y)


def hide_side(grid: Grid, spec: ArenaSpec, side,
              arena_in_world: Transform2D = Transform2D(),
              band_m: float = 0.15) -> Grid:
    """Copy of the grid with one side's band set unknown."""
    (x1, y1), (x2, y2) = side_segment(side, spec.pitch)
    rows, cols = np.mgrid[0:grid.shape[0], 0:grid.shape[1]]
    px, py = grid.to_world(rows, cols)
    ax, ay = arena_in_world.inverse().apply(px, py)
    band = ((ax >= min(x1, x2) - band_m) & (ax <= max(x1, x2) + band_m)
            & (ay >= min(y1, y2) - band_m) & (ay <= max(y1, y2) + band_m))
    return hide(grid, ~band)


def write_pgm(grid: Grid, path: str) -> str:
    """Write the grid as a map_server PGM + YAML pair; return the YAML path."""
    img = np.full(grid.shape, 205, dtype=np.uint8)
    img[grid.data == FREE] = 254
    img[grid.data == OCC] = 0
    img = np.flipud(img)
    pgm = path + '.pgm'
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode())
        f.write(img.tobytes())
    yml = path + '.yaml'
    with open(yml, 'w') as f:
        f.write(f'image: {os.path.basename(pgm)}\nmode: trinary\n'
                f'resolution: {grid.resolution}\n'
                f'origin: [{grid.origin_x}, {grid.origin_y}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return yml


# Standard test arenas (under 20 cells, SPEC_MISSION_NAV.md 2.6).

def arena_a() -> ArenaSpec:
    """
    Return a 4 x 3 block, opening east of (3, 1), interior walls.

    Prop on (1, 0) blocks the centre but leaves room; prop on (2, 1) fills
    the cell (no goal point).
    """
    return ArenaSpec(
        cells=rect(4, 3, 0, -1),
        opening=('v', 3, 1),
        interior_walls={('v', 0, 0), ('h', 1, -1), ('h', 2, 0)},
        props={(1, 0): 0.15, (2, 1): 0.3})


def arena_b() -> ArenaSpec:
    """L-shaped 4 x 4 minus a 2 x 2 corner (missing positions), opening north."""
    cells = rect(4, 4, 0, 0) - rect(2, 2, 2, 2)
    return ArenaSpec(
        cells=frozenset(cells),
        opening=('h', 0, 3),
        interior_walls={('v', 1, 1), ('h', 2, 0)},
        props={(0, 2): 0.15})


def arena_b_pocket() -> ArenaSpec:
    """Return arena_b with a prop closing the way into (2, 1) and (3, 1)."""
    spec = arena_b()
    spec.props = {(3, 0): 0.35}
    return spec


def arena_c() -> ArenaSpec:
    """5 x 3 minus (2, 1) on the east edge (a notch), opening south of (1, 0)."""
    cells = rect(5, 3, -2, 0) - {(2, 1)}
    return ArenaSpec(
        cells=frozenset(cells),
        opening=('h', 1, -1),
        interior_walls={('v', -1, 1), ('v', 0, 2)})


def arena_contract() -> ArenaSpec:
    """
    Return the contract-sample mock layout, opening east of (4, -1).

    Cells (0..4, -1..1) with the start at (0, 0), as in
    perception/lite3_perception/samples/contract/README.md, so the sample
    hints and requests name cells that exist. The wall north of the kitchen
    (2, 0) carries the QR code of the APPROACH sample. The kitchen-clinic
    curtain, the stairs (3, 0) and the terrain (4, 0), (4, 1) are not
    modelled: the fake robot is planar, so those sides and cells are open.
    """
    return ArenaSpec(
        cells=rect(5, 3, 0, -1),
        opening=('v', 4, -1),
        interior_walls={('h', 2, 0), ('v', 1, -1)})


def arena_v63(opening: Tuple[str, int, int] = ('v', 5, 2)) -> ArenaSpec:
    """
    Return a competition-shaped arena (booklet v6.3, section H, p. 28).

    A 3 x 5 block with one more cell, the final cell (drone bay), outside
    it: here beyond (4, 2). The start (0, 0) is in the first row, facing
    along the rows (+i). The bay's wall towards the drone target is not
    installed: by default its far side; pass ('h', 5, 2) or ('h', 5, 1) for
    a side wall instead. Interior walls are a made-up layout in the spirit
    of the booklet's sample (its walls cannot be read off the picture);
    stairs, terrain and the curtain are not modelled (planar).
    """
    return ArenaSpec(
        cells=frozenset(rect(5, 3, 0, 0) | {(5, 2)}),
        opening=opening,
        interior_walls={('v', 1, 0), ('v', 3, 1), ('v', 3, 2), ('h', 0, 0),
                        ('h', 0, 1), ('h', 3, 0), ('h', 3, 1)})


def arena_pipe() -> ArenaSpec:
    """
    Return a corridor of four cells for the rotating-pipe obstacle.

    Start (0, 0) facing +i; the pipe cell is (1, 0) (world3d.PIPE_FLOORS:
    the pipe lies across the corridor); then (2, 0) and the final cell
    (3, 0), open on its far side. Planar here: the pipe is in the heights.
    """
    return ArenaSpec(cells=rect(4, 1, 0, 0), opening=('v', 3, 0))


def arena_curtain() -> ArenaSpec:
    """
    Return a corridor of four cells for the curtain.

    Start (0, 0) facing +i; the curtain hangs between (1, 0) and (2, 0)
    (given to the fake robot, FAKE_ROBOT_CURTAIN: in its scan, no wall
    here); the final cell is (3, 0), open on its far side.
    """
    return ArenaSpec(cells=rect(4, 1, 0, 0), opening=('v', 3, 0))


def arena_lab() -> ArenaSpec:
    """
    Return the 20 Nov lab mock arena (config/arena_lab.yaml), 2 x 3 cells.

    Start (0, 0) facing +i; stairs in (0, 2), coming down outside the grid
    on the -i side, which is the opening (AI walk, 2026-11-21: the robot was
    at about (-0.8, 2.4) cells after the stairs; "all sides of cell below
    stairs open"). Interior walls between (0, 0) and (0, 1) and between
    (0, 1) and (0, 2), inferred from the lidar map of the walk and the route
    (neither side was crossed): UNVERIFIED against the layout photos. The
    fake robot is planar: the stairs and the terrain in (1, 0) and (1, 1)
    are flat here; runs keep out of (0, 2) as on the robot.
    """
    return ArenaSpec(
        cells=rect(2, 3, 0, 0),
        opening=('v', -1, 2),
        interior_walls={('h', 0, 0), ('h', 0, 1)})


def from_map_yaml(path: str) -> Grid:
    """
    Load a saved map (map_server PGM + YAML, arena frame) as a world grid.

    Occupied pixels become walls; free and unknown pixels free floor. For
    worlds taken from real recordings (tools/map_to_arena.py, test/maps/).
    """
    import yaml
    with open(path) as f:
        meta = yaml.safe_load(f)
    with open(os.path.join(os.path.dirname(path), meta['image']), 'rb') as f:
        if f.readline().strip() != b'P5':
            raise ValueError('expected a binary PGM')
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = (int(v) for v in line.split())
        f.readline()
        px = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
    occ = np.flipud(px) < int(255 * (1.0 - meta['occupied_thresh']))
    data = np.where(occ, OCC, FREE).astype(np.int8)
    return Grid(data, float(meta['resolution']), float(meta['origin'][0]),
                float(meta['origin'][1]))


def reveal(truth: Grid, known: np.ndarray, x: float, y: float,
           max_range_m: float = 8.0, n_rays: int = 720) -> np.ndarray:
    """Add what a 2D lidar at map (x, y) sees of the truth grid to known."""
    known = known.copy()
    step = truth.resolution / 2.0
    ranges = np.arange(0.0, max_range_m, step)
    angles = np.linspace(-math.pi, math.pi, n_rays, endpoint=False)
    px = x + np.outer(np.cos(angles), ranges)
    py = y + np.outer(np.sin(angles), ranges)
    rows, cols = truth.to_pixel(px, py)
    inside = truth.inside(rows, cols)
    occ = np.zeros(rows.shape, dtype=bool)
    occ[inside] = truth.data[rows[inside], cols[inside]] == OCC
    blocked = np.cumsum(occ, axis=1)
    visible = inside & ((blocked == 0) | (occ & (blocked == 1)))
    known[rows[visible], cols[visible]] = True
    return known


def required_cells(spec: ArenaSpec, cell_params, clearance_m: float,
                   thresholds, arena_in_world: Transform2D = Transform2D()):
    """Cells with a goal point reachable from the start on the true map."""
    from lite3_mission.core.cells import CellBook
    from lite3_mission.core.grid import safe_mask, wavefront
    truth = render(spec, arena_in_world=arena_in_world)
    safe = safe_mask(truth, thresholds, clearance_m)
    book = CellBook(cell_params)
    book.update(truth, truth.free(thresholds), safe, arena_in_world,
                list(spec.cells))
    start = tuple(int(v) for v in truth.to_pixel(arena_in_world.x,
                                                 arena_in_world.y))
    dist = wavefront(safe, start)
    out = set()
    for c in spec.cells:
        if book.goals[c] is None:
            continue
        r, col = truth.to_pixel(*arena_in_world.apply(*book.goals[c]))
        if np.isfinite(dist[r, col]):
            out.add(c)
    return out
