"""
Random arena generator with ground truth, for navigation research.

Builds a grid world in the spirit of the challenge arena (SPEC.md section 1
and 3): a rectangular arena of low wooden walls split into a start zone and
a far zone by a dividing wall that can only be crossed by the stairs; each
zone is divided into rooms on a rough grid with doorways; some internal
walls are missing (open mall areas); rubble, one curtain doorway, one
uneven-terrain cell, survivors, QR codes, hazard signs, room-type props and
the Drone Launch Area are placed at random. Nothing here is used by the
robot-side code: it is the truth that the simulated map and perception are
derived from.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

RES = 0.05                    # m per cell, as slam_toolbox
WALL_CELLS = 2                # 10 cm thick walls in the map
DOOR_M = (0.8, 1.0)
ROOM_TYPES = ['kitchen', 'bedroom', 'living_room', 'bathroom', 'office',
              'clinic']
HAZARDS = ['electrical', 'fire', 'toxic', 'radiation']

FREE, WALL, RUBBLE, STAIRS, CURTAIN, FURN = 0, 1, 2, 3, 4, 5


@dataclass
class WorldObject:
    """Something perception can see."""

    kind: str                 # survivor, qr, hazard, prop, dla, stairs, curtain, terrain
    x: float
    y: float
    label: str = ''
    room: int = -1
    oid: int = 0
    facing: Optional[float] = None   # wall-mounted: direction it faces (rad)
    radius: float = 0.0              # footprint radius of solid objects (m)


@dataclass
class Arena:
    """Ground truth for one simulated run."""

    grid: np.ndarray                 # cell type (FREE, WALL, ...), [row=y, col=x]
    rooms: np.ndarray                # true room id per cell, -1 for walls/outside
    room_types: Dict[int, str]
    zone: np.ndarray                 # 0 start zone, 1 far zone, -1 walls
    objects: List[WorldObject]
    start: Tuple[float, float, float]
    stairs: Tuple[float, float, float, float]   # x0, y0, x1, y1 (m) footprint
    stairs_entry: Tuple[Tuple[float, float], Tuple[float, float]]  # (start side, far side)
    curtain_cells: np.ndarray        # bool mask
    terrain: Tuple[float, float, float, float]
    width_m: float
    height_m: float
    seed: int = 0
    notes: List[str] = field(default_factory=list)
    # (x0, y0, x1, y1), severity: mild | moderate | severe (height variation)
    terrains: List[Tuple[Tuple[float, float, float, float], str]] = field(
        default_factory=list)
    # 'cells' layout only: pitch (m), corner of cell (0, 0) (m), (nx, ny)
    cell_pitch: float = 0.0
    cell_origin: Tuple[float, float] = (0.0, 0.0)
    cell_shape: Tuple[int, int] = (0, 0)

    def cell(self, x: float, y: float) -> Tuple[int, int]:
        """Map metres to (row, col)."""
        return int(y / RES), int(x / RES)

    def blocked_for_motion(self) -> np.ndarray:
        """Cells the robot cannot walk through with normal locomotion."""
        return self.grid != FREE

    def occludes(self) -> np.ndarray:
        """Cells that block the cameras and the lidar slice."""
        return (self.grid == WALL) | (self.grid == STAIRS) | \
            (self.grid == CURTAIN) | (self.grid == FURN)


def _m(v: float) -> int:
    return int(round(v / RES))


def _hwall(g, y, x0, x1, door: Optional[Tuple[float, float]] = None):
    r = _m(y)
    g[r - WALL_CELLS // 2:r + WALL_CELLS - WALL_CELLS // 2, _m(x0):_m(x1)] = WALL
    if door:
        g[r - WALL_CELLS:r + WALL_CELLS, _m(door[0]):_m(door[1])] = FREE


def _vwall(g, x, y0, y1, door: Optional[Tuple[float, float]] = None):
    c = _m(x)
    g[_m(y0):_m(y1), c - WALL_CELLS // 2:c + WALL_CELLS - WALL_CELLS // 2] = WALL
    if door:
        g[_m(door[0]):_m(door[1]), c - WALL_CELLS:c + WALL_CELLS] = FREE


def _reachable(g: np.ndarray, a_xy, b_xy, radius_m: float = 0.4) -> bool:
    """Whether b is reachable from a at robot width (curtain passable)."""
    from scipy import ndimage as ndi
    blocked = (g == WALL) | (g == STAIRS) | (g == RUBBLE) | (g == FURN)
    k = int(radius_m / RES)
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    free = ~ndi.binary_dilation(blocked, structure=(xx ** 2 + yy ** 2) <= k * k)
    lab, _ = ndi.label(free)
    la = lab[_m(a_xy[1]), _m(a_xy[0])]
    lb = lab[_m(b_xy[1]), _m(b_xy[0])]
    return la > 0 and la == lb


def generate(seed: int, layout: str = 'grid', max_tries: int = 50) -> Arena:
    """Generate one valid arena (stairs reachable, DLA reachable).

    layout 'grid': rooms of several metres on a wall grid (first study).
    layout 'small': halls with booths under 1 m x 1 m that the robot inspects
    from the doorway (owner: rooms in the course are under 1 m x 1 m).
    layout 'cells': the whole course is a grid of cells under 1 m that the
    robot walks through; rooms are cells with at least one full side open,
    holding toy furniture or printed images on their walls (owner feedback).
    """
    radius = 0.25 if layout == 'cells' else 0.4
    for k in range(max_tries):
        try:
            a = _generate_cells(seed * 1000 + k) if layout == 'cells' else \
                _generate(seed * 1000 + k, layout)
        except (IndexError, ValueError):
            # Small grids can run out of candidate cells: next layout.
            continue
        a.seed = seed
        dla = next(o for o in a.objects if o.kind == 'dla')
        if not a.terrains:
            a.terrains = [(a.terrain, 'moderate')]
        if _reachable(a.grid, a.start, a.stairs_entry[0], radius) and \
                _reachable(a.grid, a.stairs_entry[1], (dla.x, dla.y), radius):
            if k:
                a.notes.append(f'regenerated {k} times for connectivity')
            return a
    raise RuntimeError(f'no valid arena for seed {seed}')


def _small_rooms(g, rooms, zone, room_types, door_list, rng, xd, W, H,
                 entry) -> None:
    """Halls split by one partition per zone, plus booths under 1 x 1 m."""
    rid = 0
    for z, (zx0, zx1) in enumerate(((0.0, xd), (xd, W))):
        # One partition across the zone with one or two wide gaps.
        horizontal = rng.random() < 0.5
        lo, hi = (zx0, zx1) if horizontal else (0.0, H)
        pos = float(rng.uniform(0.35, 0.65) * H) if horizontal else \
            float(zx0 + rng.uniform(0.35, 0.65) * (zx1 - zx0))
        gaps = []
        for _ in range(int(rng.integers(1, 3))):
            for _ in range(50):
                w = float(rng.uniform(1.0, 1.4))
                a0 = float(rng.uniform(lo + 0.5, hi - 0.5 - w))
                if all(a0 > b1 + 0.8 or a0 + w < b0 - 0.8 for b0, b1 in gaps):
                    gaps.append((a0, a0 + w))
                    break
        if horizontal:
            _hwall(g, pos, lo, hi)
            for a0, a1 in gaps:
                r = _m(pos)
                g[r - WALL_CELLS:r + WALL_CELLS, _m(a0):_m(a1)] = FREE
                door_list.append(('h', pos, (a0, a1)))
        else:
            _vwall(g, pos, lo, hi)
            for a0, a1 in gaps:
                c = _m(pos)
                g[_m(a0):_m(a1), c - WALL_CELLS:c + WALL_CELLS] = FREE
                door_list.append(('v', pos, (a0, a1)))
        # Booths: interior s x s (s < 1 m), 0.1 m walls, one narrow opening.
        placed, tries = 0, 0
        target = int(rng.integers(3, 6))
        while placed < target and tries < 400:
            tries += 1
            s = float(rng.uniform(0.6, 0.95))
            x = float(rng.uniform(zx0 + 0.8, zx1 - 0.8 - s))
            y = float(rng.uniform(0.8, H - 0.8 - s))
            side = int(rng.integers(4))       # opening: 0 S, 1 N, 2 W, 3 E
            m_all, apron = 0.5, 0.9
            x0, y0, x1, y1 = x - 0.1 - m_all, y - 0.1 - m_all, \
                x + s + 0.1 + m_all, y + s + 0.1 + m_all
            if side == 0:
                y0 -= apron
            elif side == 1:
                y1 += apron
            elif side == 2:
                x0 -= apron
            else:
                x1 += apron
            if x0 < zx0 + 0.15 or x1 > zx1 - 0.15 or y0 < 0.15 or y1 > H - 0.15:
                continue
            win = g[_m(y0):_m(y1), _m(x0):_m(x1)]
            if (win != FREE).any() or \
                    min(np.hypot(x + s / 2 - ex, y + s / 2 - ey)
                        for ex, ey in entry) < 2.0:
                continue
            g[_m(y - 0.1):_m(y + s + 0.1), _m(x - 0.1):_m(x + s + 0.1)] = WALL
            g[_m(y):_m(y + s), _m(x):_m(x + s)] = FREE
            o = float(rng.uniform(0.35, 0.6))
            c0 = s / 2 - o / 2
            if side == 0:
                g[_m(y - 0.1):_m(y), _m(x + c0):_m(x + c0 + o)] = FREE
            elif side == 1:
                g[_m(y + s):_m(y + s + 0.1), _m(x + c0):_m(x + c0 + o)] = FREE
            elif side == 2:
                g[_m(y + c0):_m(y + c0 + o), _m(x - 0.1):_m(x)] = FREE
            else:
                g[_m(y + c0):_m(y + c0 + o), _m(x + s):_m(x + s + 0.1)] = FREE
            rooms[_m(y):_m(y + s), _m(x):_m(x + s)] = rid
            room_types[rid] = str(rng.choice(ROOM_TYPES))
            rid += 1
            placed += 1
        zone[:, _m(zx0):_m(zx1)][g[:, _m(zx0):_m(zx1)] != WALL] = z


def _generate(seed: int, layout: str = 'grid') -> Arena:
    """Generate one arena without validity checks."""
    rng = np.random.default_rng(seed)
    W = float(rng.uniform(13.0, 17.0))
    H = float(rng.uniform(9.0, 12.0))
    g = np.zeros((_m(H), _m(W)), np.uint8)
    _hwall(g, 0.05, 0, W)
    _hwall(g, H - 0.05, 0, W)
    _vwall(g, 0.05, 0, H)
    _vwall(g, W - 0.05, 0, H)

    # Dividing wall between the start zone (left) and far zone (right);
    # the stairs sit in a gap in it.
    xd = float(rng.uniform(0.5, 0.62) * W)
    st_len, st_w = 2.4, 1.0
    sy0 = float(rng.uniform(1.5, H - 1.5 - st_w))
    _vwall(g, xd, 0, H)
    stairs = (xd - st_len / 2, sy0, xd + st_len / 2, sy0 + st_w)
    # Side rails of the stairs as walls, the stairs footprint as STAIRS.
    g[_m(sy0):_m(sy0 + st_w), _m(stairs[0]):_m(stairs[2])] = STAIRS
    _hwall(g, sy0 - 0.05, stairs[0], stairs[2])
    _hwall(g, sy0 + st_w + 0.05, stairs[0], stairs[2])
    entry = ((stairs[0] - 0.6, sy0 + st_w / 2), (stairs[2] + 0.6, sy0 + st_w / 2))

    rooms = -np.ones_like(g, np.int32)
    zone = -np.ones_like(g, np.int8)
    room_types: Dict[int, str] = {}
    objects: List[WorldObject] = []
    notes: List[str] = []
    next_room = 0
    door_list = []   # (orientation, position, span) for curtain choice

    if layout == 'small':
        _small_rooms(g, rooms, zone, room_types, door_list, rng, xd, W, H,
                     entry)
        next_room = len(room_types)
    zones = ((0.0, xd), (xd, W)) if layout == 'grid' else ()
    for z, (zx0, zx1) in enumerate(zones):
        ncols = int(rng.integers(2, 4)) if (zx1 - zx0) > 6.5 else 2
        nrows = int(rng.integers(2, 4)) if H > 10 else 2
        xs = np.linspace(zx0, zx1, ncols + 1)
        ys = np.linspace(0, H, nrows + 1)
        xs[1:-1] += rng.uniform(-0.6, 0.6, ncols - 1)
        ys[1:-1] += rng.uniform(-0.6, 0.6, nrows - 1)
        # Cell ids, then merge some neighbours (missing walls = open areas).
        ids = np.arange(ncols * nrows).reshape(nrows, ncols)
        parent = list(range(ncols * nrows))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        walls_v = {}   # (row, col) wall left of col
        walls_h = {}
        for r in range(nrows):
            for c in range(1, ncols):
                walls_v[(r, c)] = rng.random() > 0.2
        for r in range(1, nrows):
            for c in range(ncols):
                walls_h[(r, c)] = rng.random() > 0.2
        for (r, c), present in walls_v.items():
            if not present:
                parent[find(ids[r, c])] = find(ids[r, c - 1])
        for (r, c), present in walls_h.items():
            if not present:
                parent[find(ids[r, c])] = find(ids[r - 1, c])
        # Doors: every present wall segment gets a door with some
        # probability; then guarantee connectivity with a spanning tree.
        door_v = {k: v and rng.random() < 0.5 for k, v in walls_v.items()}
        door_h = {k: v and rng.random() < 0.5 for k, v in walls_h.items()}
        conn = list(range(ncols * nrows))

        def cfind(a):
            while conn[a] != a:
                conn[a] = conn[conn[a]]
                a = conn[a]
            return a

        edges = [('v', k) for k in walls_v] + [('h', k) for k in walls_h]
        rng.shuffle(edges)
        for kind, (r, c) in edges:
            a = ids[r, c]
            b = ids[r, c - 1] if kind == 'v' else ids[r - 1, c]
            present = (walls_v if kind == 'v' else walls_h)[(r, c)]
            has_door = (door_v if kind == 'v' else door_h)[(r, c)]
            if not present or has_door:
                conn[cfind(a)] = cfind(b)
        for kind, (r, c) in edges:
            a = ids[r, c]
            b = ids[r, c - 1] if kind == 'v' else ids[r - 1, c]
            if cfind(a) != cfind(b):
                (door_v if kind == 'v' else door_h)[(r, c)] = True
                conn[cfind(a)] = cfind(b)
        for (r, c), present in walls_v.items():
            if present:
                span = (ys[r], ys[r + 1])
                door = None
                if door_v[(r, c)]:
                    w = rng.uniform(*DOOR_M)
                    d0 = rng.uniform(span[0] + 0.3, span[1] - 0.3 - w)
                    door = (d0, d0 + w)
                    door_list.append(('v', xs[c], door))
                _vwall(g, xs[c], span[0], span[1], door)
        for (r, c), present in walls_h.items():
            if present:
                span = (xs[c], xs[c + 1])
                door = None
                if door_h[(r, c)]:
                    w = rng.uniform(*DOOR_M)
                    d0 = rng.uniform(span[0] + 0.3, span[1] - 0.3 - w)
                    door = (d0, d0 + w)
                    door_list.append(('h', ys[r], door))
                _hwall(g, ys[r], span[0], span[1], door)
        # Room labels for each cell of the zone (merged cells share a room).
        roots = {}
        for r in range(nrows):
            for c in range(ncols):
                root = find(ids[r, c])
                if root not in roots:
                    roots[root] = next_room
                    room_types[next_room] = str(rng.choice(ROOM_TYPES))
                    next_room += 1
                rid = roots[root]
                sl = (slice(_m(ys[r]), _m(ys[r + 1])),
                      slice(_m(xs[c]), _m(xs[c + 1])))
                sub = rooms[sl]
                sub[g[sl] != WALL] = rid
                zone[sl][g[sl] != WALL] = z
    rooms[g == WALL] = -1
    zone[g == WALL] = -1
    rooms[g == STAIRS] = -1

    # The stairs gap must stay open on both sides: clear the dividing wall
    # around the stairs and make sure the approach is free.
    g[_m(sy0):_m(sy0 + st_w), _m(stairs[0]) - 14:_m(stairs[0])] = \
        np.where(g[_m(sy0):_m(sy0 + st_w), _m(stairs[0]) - 14:_m(stairs[0])] == WALL,
                 FREE, g[_m(sy0):_m(sy0 + st_w), _m(stairs[0]) - 14:_m(stairs[0])])
    g[_m(sy0):_m(sy0 + st_w), _m(stairs[2]):_m(stairs[2]) + 14] = \
        np.where(g[_m(sy0):_m(sy0 + st_w), _m(stairs[2]):_m(stairs[2]) + 14] == WALL,
                 FREE, g[_m(sy0):_m(sy0 + st_w), _m(stairs[2]):_m(stairs[2]) + 14])

    # Clear approach boxes in front of both stairs ends: no internal wall
    # may block the line-up (rails stay).
    for x0, x1 in ((stairs[0] - 1.2, stairs[0]), (stairs[2], stairs[2] + 1.2)):
        box = (slice(_m(sy0 - 0.1), _m(sy0 + st_w + 0.1)),
               slice(_m(max(x0, 0.2)), _m(min(x1, W - 0.2))))
        g[box] = np.where(g[box] == WALL, FREE, g[box])

    def free_spot(margin=0.45, zone_id=None, tries=500, avoid=()):
        for _ in range(tries):
            x, y = rng.uniform(0.4, W - 0.4), rng.uniform(0.4, H - 0.4)
            r, c = _m(y), _m(x)
            m = _m(margin)
            win = g[max(r - m, 0):r + m, max(c - m, 0):c + m]
            if win.size and (win == FREE).all() and \
                    (zone_id is None or zone[r, c] == zone_id) and \
                    all(np.hypot(x - ax, y - ay) > 1.0 for ax, ay in avoid):
                return x, y
        raise RuntimeError('no free spot')

    # Start in the start zone, Drone Launch Area in the far zone.
    sx, sy = free_spot(0.6, zone_id=0)
    start = (sx, sy, float(rng.uniform(-np.pi, np.pi)))
    dx, dy = free_spot(0.6, zone_id=1)
    objects.append(WorldObject('dla', dx, dy, 'drone_launch_area',
                               room=int(rooms[_m(dy), _m(dx)])))
    keep = [(sx, sy), (dx, dy), entry[0], entry[1]]

    # Curtain: one doorway in the start zone becomes a curtain.
    def _door_centre(d):
        o, pos, (lo, hi) = d
        return (pos, (lo + hi) / 2) if o == 'v' else ((lo + hi) / 2, pos)

    cand = [d for d in door_list if (d[1] < xd if d[0] == 'v' else
                                     (d[2][1] < xd)) and
            min(np.hypot(_door_centre(d)[0] - ex, _door_centre(d)[1] - ey)
                for ex, ey in entry) > 1.5]
    curtain_mask = np.zeros_like(g, bool)
    if cand:
        o, pos, (a, b) = cand[int(rng.integers(len(cand)))]
        if o == 'v':
            c = _m(pos)
            curtain_mask[_m(a):_m(b), c - 1:c + 1] = True
            cx, cy = pos, (a + b) / 2
        else:
            r = _m(pos)
            curtain_mask[r - 1:r + 1, _m(a):_m(b)] = True
            cx, cy = (a + b) / 2, pos
        g[curtain_mask] = CURTAIN
        objects.append(WorldObject('curtain', cx, cy, 'curtain'))
        keep.append((cx, cy))

    # Rubble: small boxes away from doors, the start, the DLA and the stairs.
    for _ in range(int(rng.integers(6, 12))):
        try:
            x, y = free_spot(0.8, avoid=keep)
        except RuntimeError:
            break
        w, h = rng.uniform(0.2, 0.5, 2)
        g[_m(y):_m(y + h), _m(x):_m(x + w)] = RUBBLE
        keep.append((x, y))
    rooms[g == RUBBLE] = rooms[g == RUBBLE]  # rubble stays inside its room

    # Uneven terrain cell (free in the map, flagged by perception).
    tx, ty = free_spot(0.7, avoid=keep)
    terrain = (tx - 0.5, ty - 0.5, tx + 0.5, ty + 0.5)
    objects.append(WorldObject('terrain', tx, ty, 'uneven_terrain'))
    keep.append((tx, ty))
    objects.append(WorldObject('stairs', entry[0][0] + 0.3, entry[0][1],
                               'stairs_bottom_start'))
    objects.append(WorldObject('stairs', entry[1][0] - 0.3, entry[1][1],
                               'stairs_bottom_far'))

    # Mission objects.
    room_ids = sorted(room_types)
    for i in range(int(rng.integers(2, 4))):
        x, y = free_spot(0.4, avoid=keep)
        objects.append(WorldObject('survivor', x, y, 'person',
                                   room=int(rooms[_m(y), _m(x)])))
        keep.append((x, y))
    for rid in room_ids:
        cells = np.argwhere((rooms == rid) & (g == FREE))
        if len(cells) == 0:
            continue
        for _ in range(50):
            r, c = cells[int(rng.integers(len(cells)))]
            x, y = (c + 0.5) * RES, (r + 0.5) * RES
            if all(np.hypot(x - a, y - b) > 0.8 for a, b in keep):
                objects.append(WorldObject('prop', x, y, room_types[rid],
                                           room=rid))
                keep.append((x, y))
                break
    hz = list(rng.permutation(HAZARDS)[:2])
    for i, label in enumerate(hz):
        x, y = free_spot(0.4, avoid=keep)
        objects.append(WorldObject('hazard', x, y, label,
                                   room=int(rooms[_m(y), _m(x)])))
        keep.append((x, y))
    for i in range(2):
        x, y = free_spot(0.4, avoid=keep)
        objects.append(WorldObject('qr', x, y, f'QR-{seed}-{i}',
                                   room=int(rooms[_m(y), _m(x)]),
                                   facing=float(rng.uniform(-np.pi, np.pi))))
        keep.append((x, y))
    for i, o in enumerate(objects):
        o.oid = i + 1
    return Arena(g, rooms, room_types, zone, objects, start, stairs, entry,
                 curtain_mask, terrain, W, H, seed, notes)


CELL_WALL = 1                # 5 cm boards in the grid layout
# 'cells' layout shape (assumptions unless noted); run.py may override per
# experiment. Ranges are (low, high) for rng.uniform / rng.integers.
CELLS = dict(pitch=(0.75, 0.95), nx=(10, 15), ny=(7, 11), n_terrain=2)
CELLS_DEFAULT = dict(CELLS)


def _generate_cells(seed: int) -> Arena:
    """Grid course of cells under 1 m (see generate)."""
    rng = np.random.default_rng(seed)
    c = float(rng.uniform(*CELLS['pitch']))  # cell pitch, m
    nx, ny = int(rng.integers(*CELLS['nx'])), int(rng.integers(*CELLS['ny']))
    o = 0.05
    W, H = nx * c + 2 * o, ny * c + 2 * o
    g = np.zeros((_m(H), _m(W)), np.uint8)
    rooms = -np.ones_like(g, np.int32)
    zone = -np.ones_like(g, np.int8)
    objects: List[WorldObject] = []

    def x0(i):
        return o + i * c

    def y0(j):
        return o + j * c

    def centre(i, j):
        return x0(i) + c / 2, y0(j) + c / 2

    # Zones split by a dividing line between columns kd-1 and kd; the stairs
    # occupy cells (kd-1, js) and (kd, js) and cross it.
    kd = int(rng.integers(nx // 2 - 1, nx // 2 + 2))
    # Small grids: keep a cell before the stairs (kd - 2 >= 0) and after
    # them (kd + 1 <= nx - 1). No effect for nx >= 8.
    kd = min(max(kd, 2), nx - 2)
    js = int(rng.integers(1, ny - 1))
    stairs_cells = {(kd - 1, js), (kd, js)}
    zone_of = {(i, j): (0 if i < kd else 1) for i in range(nx) for j in range(ny)}
    # Walls between neighbours: True = wall present. Keys (i, j, 'E'|'N').
    wall = {}
    for i in range(nx):
        for j in range(ny):
            if i + 1 < nx:
                wall[(i, j, 'E')] = True
            if j + 1 < ny:
                wall[(i, j, 'N')] = True

    def nbrs(i, j):
        for di, dj, key in ((1, 0, (i, j, 'E')), (-1, 0, (i - 1, j, 'E')),
                            (0, 1, (i, j, 'N')), (0, -1, (i, j - 1, 'N'))):
            a, b = i + di, j + dj
            if 0 <= a < nx and 0 <= b < ny:
                yield a, b, key

    # Spanning tree per zone (random DFS), then extra openings for loops.
    for z in (0, 1):
        cells = [k for k, v in zone_of.items() if v == z and k not in stairs_cells]
        start = cells[int(rng.integers(len(cells)))]
        seen, stack = {start}, [start]
        while stack:
            i, j = stack[-1]
            opts = [(a, b, key) for a, b, key in nbrs(i, j)
                    if (a, b) not in seen and zone_of[(a, b)] == z and
                    (a, b) not in stairs_cells]
            if not opts:
                stack.pop()
                continue
            a, b, key = opts[int(rng.integers(len(opts)))]
            wall[key] = False
            seen.add((a, b))
            stack.append((a, b))
        for (i, j, d), present in list(wall.items()):
            a, b = (i + 1, j) if d == 'E' else (i, j + 1)
            if present and zone_of[(i, j)] == zone_of[(a, b)] == z and \
                    (i, j) not in stairs_cells and (a, b) not in stairs_cells \
                    and rng.random() < 0.3:
                wall[(i, j, d)] = False
    # Stairs: open along their axis to the entry cells, walled at the sides.
    wall[(kd - 2, js, 'E')] = False
    wall[(kd - 1, js, 'E')] = False
    wall[(kd, js, 'E')] = False

    # Draw: boundary, then every present wall.
    g[:, :_m(o)] = WALL
    g[:, _m(W - o):] = WALL
    g[:_m(o), :] = WALL
    g[_m(H - o):, :] = WALL
    t = CELL_WALL
    for (i, j, d), present in wall.items():
        if not present:
            continue
        if d == 'E':
            col = _m(x0(i + 1))
            g[_m(y0(j)):_m(y0(j + 1)) + t, col - t + 1:col + 1] = WALL
        else:
            row = _m(y0(j + 1))
            g[row - t + 1:row + 1, _m(x0(i)):_m(x0(i + 1)) + t] = WALL
    for i, j in stairs_cells:
        g[_m(y0(j)) + t:_m(y0(j + 1)) - t + 1, _m(x0(i)):_m(x0(i + 1))] = STAIRS
    sx0, sy = x0(kd - 1), y0(js)
    stairs = (sx0, sy, x0(kd + 1), sy + c)
    entry = (centre(kd - 2, js), centre(kd + 1, js))
    for (i, j), z in zone_of.items():
        sl = (slice(_m(y0(j)), _m(y0(j + 1))), slice(_m(x0(i)), _m(x0(i + 1))))
        zone[sl][g[sl] == FREE] = z

    def open_sides(i, j):
        return [(a, b) for a, b, key in nbrs(i, j) if not wall[key]]

    def closed_sides(i, j):
        """(direction name, facing angle into the cell) of walled sides."""
        out = []
        for name, key, ang in (('E', (i, j, 'E'), np.pi), ('W', (i - 1, j, 'E'), 0.0),
                               ('N', (i, j, 'N'), -np.pi / 2), ('S', (i, j - 1, 'N'), np.pi / 2)):
            border = (name == 'E' and i == nx - 1) or (name == 'W' and i == 0) or \
                (name == 'N' and j == ny - 1) or (name == 'S' and j == 0)
            if border or wall.get(key, False):
                out.append((name, ang))
        return out

    def on_wall(i, j, name):
        cx, cy = centre(i, j)
        off = c / 2 - 0.05
        return {'E': (cx + off, cy), 'W': (cx - off, cy),
                'N': (cx, cy + off), 'S': (cx, cy - off)}[name]

    free_cells = [k for k in zone_of if k not in stairs_cells]
    entries = {(kd - 2, js), (kd + 1, js)}
    # Start in zone 0 away from the stairs; DLA in zone 1.
    def stairs_dist(k):
        return abs(k[0] - (kd - 2)) + abs(k[1] - js)

    z0 = [k for k in free_cells if zone_of[k] == 0 and stairs_dist(k) >= 3]
    if not z0:
        # Small grids: start as far from the stairs as the zone allows.
        far = max(stairs_dist(k) for k in free_cells if zone_of[k] == 0)
        z0 = [k for k in free_cells if zone_of[k] == 0 and
              stairs_dist(k) == far]
    st = z0[int(rng.integers(len(z0)))]
    sx, sy_ = centre(*st)
    start = (sx, sy_, float(rng.uniform(-np.pi, np.pi)))
    z1 = [k for k in free_cells if zone_of[k] == 1 and k not in entries]
    dla_cell = z1[int(rng.integers(len(z1)))]
    used = {st, dla_cell} | entries
    objects.append(WorldObject('dla', *centre(*dla_cell), 'drone_launch_area'))

    # Rooms: dead-end cells (one open side) get furniture or a printed image;
    # a few through-cells (two open sides) get a printed image only, so the
    # route through them stays clear.
    room_types: Dict[int, str] = {}
    rid = 0
    dead = [k for k in free_cells if len(open_sides(*k)) == 1 and k not in used]
    through = [k for k in free_cells if len(open_sides(*k)) == 2 and k not in used]
    rng.shuffle(dead)
    rng.shuffle(through)
    picks = [(k, True) for k in dead[:int(rng.integers(5, 9))]] + \
        [(k, False) for k in through[:int(rng.integers(1, 4))]]
    furnished = set()
    for (i, j), may_block in picks:
        rtype = str(rng.choice(ROOM_TYPES))
        sl = (slice(_m(y0(j)) + t, _m(y0(j + 1)) - t + 1),
              slice(_m(x0(i)) + t, _m(x0(i + 1)) - t + 1))
        rooms[sl] = rid
        room_types[rid] = rtype
        if may_block and rng.random() < 0.6:
            furnished.add((i, j))
            # Toy furniture filling 30-70 % of the cell, at the back.
            (oa, ob), = open_sides(i, j)
            fw = float(rng.uniform(0.55, 0.85)) * c
            fd = float(rng.uniform(0.45, 0.8)) * c
            cx, cy = centre(i, j)
            dx, dy = oa - i, ob - j          # towards the open side
            if dx:
                fx0 = cx - dx * (c / 2 - 0.08) - (fd if dx > 0 else 0)
                fx0 = min(fx0, cx + c / 2 - 0.08 - fd) if dx < 0 else fx0
                fx0 = cx - c / 2 + 0.08 if dx > 0 else cx + c / 2 - 0.08 - fd
                fy0 = cy - fw / 2
                fbox = (fx0, fy0, fx0 + fd, fy0 + fw)
            else:
                fy0 = cy - c / 2 + 0.08 if dy > 0 else cy + c / 2 - 0.08 - fd
                fx0 = cx - fw / 2
                fbox = (fx0, fy0, fx0 + fw, fy0 + fd)
            g[_m(fbox[1]):_m(fbox[3]), _m(fbox[0]):_m(fbox[2])] = FURN
            objects.append(WorldObject(
                'prop', (fbox[0] + fbox[2]) / 2, (fbox[1] + fbox[3]) / 2,
                rtype, room=rid, radius=min(fbox[2] - fbox[0], fbox[3] - fbox[1]) / 2))
        else:
            sides = closed_sides(i, j)
            name, ang = sides[int(rng.integers(len(sides)))]
            px, py = on_wall(i, j, name)
            objects.append(WorldObject('prop', px, py, rtype, room=rid,
                                       facing=ang))
        used.add((i, j))
        rid += 1

    # Terrain: two through-cells (at least two open sides) of random
    # severity (height variation, assumption: mild 3 cm, moderate 7 cm,
    # severe 12 cm).
    tcand = [k for k in free_cells if len(open_sides(*k)) >= 2 and k not in used]
    rng.shuffle(tcand)
    terrains = []
    for tc in tcand[:CELLS['n_terrain']]:
        used.add(tc)
        rect = (x0(tc[0]), y0(tc[1]), x0(tc[0] + 1), y0(tc[1] + 1))
        sev = str(rng.choice(['mild', 'moderate', 'severe']))
        terrains.append((rect, sev))
        objects.append(WorldObject('terrain', *centre(*tc), sev))
    terrain = terrains[0][0]
    # Low debris (4-9 cm): below the lidar slice band, so only the ToF sees
    # it. On route cells, off-centre so the route stays passable.
    route = [k for k in free_cells if k not in used and k not in entries
             and len(open_sides(*k)) >= 2]
    rng.shuffle(route)
    for k in route[:int(rng.integers(2, 5))]:
        cx, cy = centre(*k)
        ang = float(rng.uniform(-np.pi, np.pi))
        objects.append(WorldObject('debris', cx + 0.2 * np.cos(ang),
                                   cy + 0.2 * np.sin(ang), 'low_debris',
                                   radius=float(rng.uniform(0.07, 0.12))))
        used.add(k)
    objects.append(WorldObject('stairs', entry[0][0] + c * 0.3, entry[0][1],
                               'stairs_bottom_start'))
    objects.append(WorldObject('stairs', entry[1][0] - c * 0.3, entry[1][1],
                               'stairs_bottom_far'))

    # Curtain: one open side between two zone-0 cells becomes a faux wall.
    curtain_mask = np.zeros_like(g, bool)
    def curtain_cands(zone, taken):
        return [(k, d) for k, d in ((key[:2], key[2])
                                    for key, v in wall.items() if not v)
                if zone_of[k] == zone and k not in stairs_cells and
                (k[0] + (d == 'E'), k[1] + (d == 'N')) not in stairs_cells and
                k not in entries and k not in taken and
                (k[0] + (d == 'E'), k[1] + (d == 'N')) not in taken and
                zone_of.get((k[0] + (d == 'E'), k[1] + (d == 'N'))) == zone]

    # Start zone first; small grids may only have room in the far zone, and
    # in grids of under 20 cells every cell may hold a scene, so last of all
    # allow any pair except the start, the final cell and furnished cells.
    keep = {st, dla_cell} | furnished      # never push into furniture
    cand = curtain_cands(0, used) or curtain_cands(1, used) or \
        curtain_cands(0, keep) or curtain_cands(1, keep)
    # (curtains sit on traversal routes, never at a room: owner feedback)
    if cand:
        (ci, cj), d = cand[int(rng.integers(len(cand)))]
        if d == 'E':
            col = _m(x0(ci + 1))
            curtain_mask[_m(y0(cj)) + t:_m(y0(cj + 1)), col - 1:col + 1] = True
            cx, cy = x0(ci + 1), y0(cj) + c / 2
        else:
            row = _m(y0(cj + 1))
            curtain_mask[row - 1:row + 1, _m(x0(ci)) + t:_m(x0(ci + 1))] = True
            cx, cy = x0(ci) + c / 2, y0(cj + 1)
        g[curtain_mask] = CURTAIN
        objects.append(WorldObject('curtain', cx, cy, 'curtain', radius=0.05))

    # Survivors (toy figures, no map footprint), QR codes and hazard signs on
    # walls facing into a cell.
    # Wall images and survivors never share a cell with furniture: printed
    # images may be in dead ends but are not blocked by objects (owner).
    rest = [k for k in free_cells if k not in entries and k not in furnished]
    for _ in range(int(rng.integers(2, 4))):
        k = rest[int(rng.integers(len(rest)))]
        cx, cy = centre(*k)
        objects.append(WorldObject('survivor', cx + float(rng.uniform(-0.15, 0.15)),
                                   cy + float(rng.uniform(-0.15, 0.15)), 'person',
                                   room=int(rooms[_m(cy), _m(cx)])))
    for kind, labels in (('qr', [f'QR-{seed}-{n}' for n in range(2)]),
                         ('hazard', list(rng.permutation(HAZARDS)[:2]))):
        for label in labels:
            for _ in range(50):
                k = rest[int(rng.integers(len(rest)))]
                sides = closed_sides(*k)
                if sides:
                    name, ang = sides[int(rng.integers(len(sides)))]
                    px, py = on_wall(*k, name)
                    objects.append(WorldObject(kind, px, py, str(label),
                                               room=int(rooms[_m(py), _m(px)]),
                                               facing=ang))
                    break
    for n, ob in enumerate(objects):
        ob.oid = n + 1
    a = Arena(g, rooms, room_types, zone, objects, start, stairs, entry,
              curtain_mask, terrain, W, H, seed,
              [f'cell {c:.2f} m, {nx} x {ny} cells'], terrains)
    a.cell_pitch, a.cell_origin, a.cell_shape = c, (o, o), (nx, ny)
    return a
