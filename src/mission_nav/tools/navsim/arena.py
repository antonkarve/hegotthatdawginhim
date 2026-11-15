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

FREE, WALL, RUBBLE, STAIRS, CURTAIN = 0, 1, 2, 3, 4


@dataclass
class WorldObject:
    """Something perception can see."""

    kind: str                 # survivor, qr, hazard, prop, dla, stairs, curtain, terrain
    x: float
    y: float
    label: str = ''
    room: int = -1
    oid: int = 0
    facing: Optional[float] = None   # for wall-mounted QR / signs (rad)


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

    def cell(self, x: float, y: float) -> Tuple[int, int]:
        """Map metres to (row, col)."""
        return int(y / RES), int(x / RES)

    def blocked_for_motion(self) -> np.ndarray:
        """Cells the robot cannot walk through with normal locomotion."""
        return self.grid != FREE

    def occludes(self) -> np.ndarray:
        """Cells that block the cameras and the lidar slice."""
        return (self.grid == WALL) | (self.grid == STAIRS) | \
            (self.grid == CURTAIN)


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
    blocked = (g == WALL) | (g == STAIRS) | (g == RUBBLE)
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
    """
    for k in range(max_tries):
        a = _generate(seed * 1000 + k, layout)
        a.seed = seed
        dla = next(o for o in a.objects if o.kind == 'dla')
        if _reachable(a.grid, a.start, a.stairs_entry[0]) and \
                _reachable(a.grid, a.stairs_entry[1], (dla.x, dla.y)):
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
