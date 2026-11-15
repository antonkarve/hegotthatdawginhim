"""
Simulated map building and perception events for navigation research.

No IMU or lidar data is simulated. Instead:

- Mapper: the robot's occupancy map (-1 unknown, 0 free, 100 occupied, at
  0.05 m) is revealed by line of sight from the robot over the true arena,
  within the lidar range, as a converged SLAM map would show it.
- Perception: world objects produce contract-style events when they are in
  a camera's field of view, in range and in line of sight: Hint (stairs,
  curtain, terrain), AttentionRequest (QR too far, VLM unsure) and the
  Report-level findings used for scoring (survivors after two sightings
  per rule 13, room types and hazards after a simulated VLM query with
  latency and a queue of one).
- Planner: shortest paths on a 0.1 m grid of known free space inflated by
  the robot radius (scipy csgraph Dijkstra).
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy import ndimage as ndi

import arena as A

RES = A.RES

# Sensor model (SPEC.md section 3; starting values for research).
LIDAR_RANGE_M = 8.0
LIDAR_RAYS = 720
# (yaw offset, horizontal FOV, range, global shutter): front Orbbec RGB
# (rolling shutter assumed) + two global-shutter side cameras (owner plan).
CAMERAS = [
    (0.0, np.radians(90), 4.0, False),
    (np.pi / 2, np.radians(110), 3.0, True),
    (-np.pi / 2, np.radians(110), 3.0, True),
]
FRONT_ONLY = CAMERAS[:1]
# Rolling-shutter blur: detection chance drops while the robot turns fast
# (assumption: halved above 0.3 rad/s); global-shutter cameras unaffected.
BLUR_YAW_RATE = 0.3
BLUR_FACTOR = 0.5
# VL53L7CX ToF at the front, pitched down (spec D4: 8 x 8 zones, 60 x 60 deg,
# up to 3.5 m). Mount height and pitch are assumptions; footprint on the
# floor approximated as a 60 deg sector from TOF_NEAR_M to TOF_FAR_M ahead.
TOF_HALF_FOV = np.radians(30)
TOF_NEAR_M = 0.15
TOF_FAR_M = 1.2
TOF_NOISE_M = 0.01
DETECT_P = 0.6                # per frame, when visible
QR_DECODE_M = 1.2
VLM_LATENCY_S = 3.5
VLM_UNSURE_P = 0.3
HINT_RANGE = {'stairs': 4.0, 'curtain': 3.0, 'terrain': 3.0, 'dla': 4.0}
COVER_RANGE_M = 3.0           # range at which camera coverage counts as useful
PRINT_RANGE_M = 3.0           # printed images on walls readable up to here
WALL_VIEW_MAX = np.radians(70)  # wall images need a view within this of square-on
HINT_NOISE_M = 0.2
REQUEST_LIFETIME_S = 45.0


def _ray_cells(x, y, angles, rng_m):
    steps = np.arange(1, int(rng_m / RES))
    xs = x + np.outer(np.cos(angles), steps * RES)
    ys = y + np.outer(np.sin(angles), steps * RES)
    return (ys / RES).astype(int), (xs / RES).astype(int)


def camera_rays(x, y, yaw):
    """Ray angles and ranges covered by the cameras at a pose."""
    angs, rngs = [], []
    for off, fov, rng, _ in CAMERAS:
        n = int(np.degrees(fov) * 2)
        a = yaw + off + np.linspace(-fov / 2, fov / 2, n)
        angs.append(a)
        rngs.append(np.full(n, min(rng, COVER_RANGE_M)))
    return np.concatenate(angs), np.concatenate(rngs)


class Mapper:
    """Reveals the robot's map by line of sight over the true arena."""

    def __init__(self, arena: A.Arena) -> None:
        self.a = arena
        self.map = -np.ones(arena.grid.shape, np.int8)
        self._occ = arena.occludes() | (arena.grid == A.RUBBLE)
        self.paused = False

    def update(self, x: float, y: float) -> None:
        """Add one scan from (x, y) unless mapping is paused."""
        if self.paused:
            return
        h, w = self.map.shape
        ang = np.linspace(-np.pi, np.pi, LIDAR_RAYS, endpoint=False)
        rr, cc = _ray_cells(x, y, ang, LIDAR_RANGE_M)
        inside = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
        rr = np.clip(rr, 0, h - 1)
        cc = np.clip(cc, 0, w - 1)
        hit = self._occ[rr, cc] & inside
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), hit.shape[1])
        idx = np.arange(hit.shape[1])[None, :]
        free = (idx < first[:, None]) & inside
        self.map[rr[free], cc[free]] = 0
        rows = np.arange(len(ang))[first < hit.shape[1]]
        self.map[rr[rows, first[rows]], cc[rows, first[rows]]] = 100

    def camera_cover(self, x: float, y: float, yaw: float,
                     seen: np.ndarray, faces: Optional[np.ndarray] = None,
                     max_incidence: float = np.radians(70)) -> None:
        """Mark cells the cameras see from this pose (incl. the wall hit).

        faces, if given, gets the free cell in front of each surface hit
        within range at no more than max_incidence from square-on: where a
        printed image on that surface could be read.
        """
        h, w = seen.shape
        ang, rng = camera_rays(x, y, yaw)
        rr, cc = _ray_cells(x, y, ang, rng.max())
        steps = np.arange(1, rr.shape[1] + 1)[None, :] * RES
        inside = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w) & \
            (steps <= rng[:, None])
        rr = np.clip(rr, 0, h - 1)
        cc = np.clip(cc, 0, w - 1)
        hit = self._occ[rr, cc] & inside
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), hit.shape[1])
        idx = np.arange(hit.shape[1])[None, :]
        ok = (idx <= first[:, None]) & inside
        seen[rr[ok], cc[ok]] = True
        if faces is not None:
            rows = np.arange(len(ang))[(first < hit.shape[1]) & (first > 0)]
            if len(rows):
                hr, hc = rr[rows, first[rows]], cc[rows, first[rows]]
                pr, pc = rr[rows, first[rows] - 1], cc[rows, first[rows] - 1]
                # Face direction from the step into the surface (grid maps
                # are axis-aligned here): a column step meets an upright
                # face, a row step a level one. Edge filters fail on walls
                # one cell thick.
                col_step = hc != pc
                row_step = hr != pr
                ca, sa = np.abs(np.cos(ang[rows])), np.abs(np.sin(ang[rows]))
                cosi = np.where(col_step & ~row_step, ca,
                                np.where(row_step & ~col_step, sa,
                                         np.maximum(ca, sa)))
                good = cosi >= np.cos(max_incidence)
                faces[pr[good], pc[good]] = True


def visible(occ: np.ndarray, x0, y0, x1, y1) -> bool:
    """Line of sight between two points over an occluder grid."""
    n = int(max(abs(x1 - x0), abs(y1 - y0)) / RES) + 1
    xs = np.linspace(x0, x1, n)[1:-1]
    ys = np.linspace(y0, y1, n)[1:-1]
    r = (ys / RES).astype(int)
    c = (xs / RES).astype(int)
    return not occ[r, c].any()


@dataclass
class Event:
    """A perception output as mission_nav would receive it."""

    kind: str                 # hint, attention, cancel, report
    t: float
    sub: str                  # hint kind / request type / report kind
    x: float = 0.0
    y: float = 0.0
    oid: int = 0
    label: str = ''
    request_id: int = 0
    priority: int = 0
    expires: float = 0.0
    confidence: float = 1.0


@dataclass
class Scoreboard:
    """Booklet scoring inputs (SPEC.md section 1), filled by the sim."""

    survivors: set = field(default_factory=set)
    qr: set = field(default_factory=set)
    rooms_typed: set = field(default_factory=set)
    hazards: set = field(default_factory=set)
    terrain_passed: bool = False
    stairs_crossed: bool = False
    curtains_passed: int = 0
    completed: bool = False


class Perception:
    """Simulated perception section: events from world objects."""

    def __init__(self, arena: A.Arena, seed: int) -> None:
        self.a = arena
        self.rng = np.random.default_rng(seed + 1000)
        self.occ = arena.occludes()
        self.sightings: Dict[int, List[float]] = {}
        self.vlm_busy_until = 0.0
        self.vlm_queue: List[A.WorldObject] = []
        self.vlm_done: set = set()
        self.vlm_unsure_sent: set = set()
        self.next_request = 1
        self.open_requests: Dict[int, int] = {}   # oid -> request_id
        self.score = Scoreboard()
        self.seen_ids: set = set()
        self.first_seen: Dict[int, float] = {}

    def _in_view(self, o, x, y, yaw) -> Optional[float]:
        v = self._view(o, x, y, yaw)
        return None if v is None else v[0]

    def _view(self, o, x, y, yaw) -> Optional[Tuple[float, bool]]:
        """(distance, seen by a global-shutter camera) or None."""
        d = np.hypot(o.x - x, o.y - y)
        bearing = np.arctan2(o.y - y, o.x - x)
        if o.facing is not None:
            # A printed image is read only from the side it faces.
            view = np.angle(np.exp(1j * (bearing + np.pi - o.facing)))
            if abs(view) > WALL_VIEW_MAX:
                return None
        best = None
        for off, fov, rng, gs in CAMERAS:
            diff = np.angle(np.exp(1j * (bearing - yaw - off)))
            limit = HINT_RANGE.get(o.kind, rng)
            if o.facing is not None and o.kind != 'qr':
                limit = min(limit, PRINT_RANGE_M)
            if abs(diff) <= fov / 2 and d <= limit:
                # Stop the sight line at the object's surface: curtains,
                # stairs and furniture are occluders themselves.
                k = max(d - max(o.radius, 0.15), 0.0) / max(d, 1e-6)
                if visible(self.occ, x, y, x + (o.x - x) * k,
                           y + (o.y - y) * k):
                    if gs:
                        return d, True
                    best = (d, False)
        return best

    def step(self, t: float, x: float, y: float, yaw: float,
             state: str, yaw_rate: float = 0.0) -> List[Event]:
        """One perception cycle; returns events for mission_nav."""
        ev: List[Event] = []
        unreliable = state in ('ON_STAIRS', 'PUSHING_CURTAIN')
        for o in self.a.objects:
            if o.kind == 'debris':
                continue          # below camera interest; the ToF handles it
            v = self._view(o, x, y, yaw)
            if v is None or unreliable:
                continue
            d, gs = v
            p_det = DETECT_P if gs or yaw_rate <= BLUR_YAW_RATE else \
                DETECT_P * BLUR_FACTOR
            if self.rng.random() > p_det:
                continue
            self.seen_ids.add(o.oid)
            self.first_seen.setdefault(o.oid, t)
            if o.kind in ('stairs', 'curtain', 'terrain', 'dla'):
                ev.append(Event('hint', t, o.kind,
                                o.x + self.rng.normal(0, HINT_NOISE_M),
                                o.y + self.rng.normal(0, HINT_NOISE_M),
                                oid=o.oid, label=o.label, confidence=0.8))
            elif o.kind == 'survivor':
                s = self.sightings.setdefault(o.oid, [])
                if not s or t - s[-1] > 1.0:
                    s.append(t)
                if len(s) >= 2:
                    self.score.survivors.add(o.oid)
            elif o.kind == 'qr':
                if d <= QR_DECODE_M:
                    self.score.qr.add(o.oid)
                    rid = self.open_requests.pop(o.oid, None)
                    if rid:
                        ev.append(Event('cancel', t, 'APPROACH',
                                        request_id=rid))
                elif o.oid not in self.score.qr and \
                        o.oid not in self.open_requests:
                    rid = self.next_request
                    self.next_request += 1
                    self.open_requests[o.oid] = rid
                    ev.append(Event('attention', t, 'APPROACH', o.x, o.y,
                                    oid=o.oid, request_id=rid, priority=2,
                                    expires=t + REQUEST_LIFETIME_S))
            elif o.kind in ('prop', 'hazard'):
                if o.oid not in self.vlm_done and o not in self.vlm_queue:
                    self.vlm_queue.append(o)
        # VLM: one query at a time, fixed latency.
        if self.vlm_queue and t >= self.vlm_busy_until:
            o = self.vlm_queue.pop(0)
            self.vlm_busy_until = t + VLM_LATENCY_S
            unsure = self.rng.random() < VLM_UNSURE_P and \
                o.oid not in self.vlm_unsure_sent
            if unsure:
                self.vlm_unsure_sent.add(o.oid)
                rid = self.next_request
                self.next_request += 1
                ev.append(Event('attention', t + VLM_LATENCY_S, 'SECOND_VIEW',
                                o.x, o.y, oid=o.oid, request_id=rid,
                                priority=1,
                                expires=t + VLM_LATENCY_S + REQUEST_LIFETIME_S))
            else:
                self.vlm_done.add(o.oid)
                if o.kind == 'prop':
                    self.score.rooms_typed.add(o.room)
                else:
                    self.score.hazards.add(o.oid)
        return ev


class Planner:
    """Shortest paths over known free space, inflated by the robot radius."""

    def __init__(self, robot_radius_m: float = 0.3, cell_m: float = 0.1):
        if cell_m < RES - 1e-9:
            raise ValueError('planner cell smaller than the map cell')
        self.k = int(round(cell_m / RES))
        self.cell = cell_m
        self.inflate = int(np.ceil(robot_radius_m / cell_m))

    def coarse(self, m: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Return (traversable, known) on the coarse grid."""
        k = self.k
        h, w = m.shape[0] // k * k, m.shape[1] // k * k
        blk = m[:h, :w].reshape(h // k, k, w // k, k)
        occ = (blk == 100).any(axis=(1, 3))
        unknown = (blk == -1).all(axis=(1, 3))
        free = ~occ & ~unknown
        if self.inflate:
            st = np.ones((2 * self.inflate + 1,) * 2, bool)
            yy, xx = np.mgrid[-self.inflate:self.inflate + 1,
                              -self.inflate:self.inflate + 1]
            st = (xx ** 2 + yy ** 2) <= self.inflate ** 2
            occ_i = ndi.binary_dilation(occ, structure=st)
        else:
            occ_i = occ
        return free & ~occ_i, ~unknown

    def graph(self, trav: np.ndarray):
        """Sparse 8-connected graph over traversable cells."""
        h, w = trav.shape
        idx = np.arange(h * w).reshape(h, w)
        rows, cols, wts = [], [], []
        # Each offset pairs cell (r, c) with (r + dr, c + dc).
        for dr, dc, cst in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.4142),
                            (1, -1, 1.4142)):
            r0, r1 = 0, h - dr
            c0, c1 = max(0, -dc), w - max(0, dc)
            a = trav[r0:r1, c0:c1]
            b = trav[r0 + dr:r1 + dr, c0 + dc:c1 + dc]
            both = a & b
            rows.append(idx[r0:r1, c0:c1][both])
            cols.append(idx[r0 + dr:r1 + dr, c0 + dc:c1 + dc][both])
            wts.append(np.full(both.sum(), cst))
        r = np.concatenate(rows)
        c = np.concatenate(cols)
        wv = np.concatenate(wts) * self.cell
        return csr_matrix((np.r_[wv, wv], (np.r_[r, c], np.r_[c, r])),
                          shape=(h * w, h * w))

    def field(self, g, shape, x: float, y: float):
        """Distances (m) and predecessors from the cell at (x, y)."""
        h, w = shape
        r = min(max(int(y / self.cell), 0), h - 1)
        c = min(max(int(x / self.cell), 0), w - 1)
        d, pred = dijkstra(g, indices=r * w + c, return_predecessors=True)
        return d.reshape(h, w), pred

    def path(self, pred, shape, goal_rc) -> List[Tuple[float, float]]:
        """Waypoints (m) from the field's source to goal_rc."""
        h, w = shape
        node = goal_rc[0] * w + goal_rc[1]
        out = []
        while node >= 0:
            r, c = divmod(node, w)
            out.append(((c + 0.5) * self.cell, (r + 0.5) * self.cell))
            node = pred[node]
        return out[::-1]

    def nearest_trav(self, trav: np.ndarray, x: float, y: float,
                     max_m: float = 1.0) -> Optional[Tuple[int, int]]:
        """Closest traversable planner cell to a point, within max_m."""
        r0, c0 = int(y / self.cell), int(x / self.cell)
        rad = int(max_m / self.cell)
        rs, cs = max(r0 - rad, 0), max(c0 - rad, 0)
        win = trav[rs:r0 + rad + 1, cs:c0 + rad + 1]
        rr, cc = np.nonzero(win)
        if len(rr) == 0:
            return None
        d2 = (rr + rs - r0) ** 2 + (cc + cs - c0) ** 2
        j = int(np.argmin(d2))
        if d2[j] > rad * rad:
            return None
        return int(rr[j] + rs), int(cc[j] + cs)


def tof_sees(occ: np.ndarray, x: float, y: float, yaw: float,
             px: float, py: float) -> bool:
    """Whether a floor point lies in the ToF footprint with a clear view."""
    dx, dy = px - x, py - y
    fwd = dx * np.cos(yaw) + dy * np.sin(yaw)
    if not TOF_NEAR_M <= fwd <= TOF_FAR_M:
        return False
    if abs(np.arctan2(-dx * np.sin(yaw) + dy * np.cos(yaw), fwd)) > TOF_HALF_FOV:
        return False
    return visible(occ, x, y, px, py)
