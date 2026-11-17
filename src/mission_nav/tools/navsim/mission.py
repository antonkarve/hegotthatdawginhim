"""
Mission controller under study, and the closed-loop simulation around it.

The controller only sees what mission_nav would see on the robot: its own
occupancy map, its pose, and perception events (hints, attention requests).
It follows SPEC_MISSION_NAV.md 2.5-2.10 and SPEC.md 7.3:

- objectives from frontiers on the map, chosen by a pluggable strategy
  (nearest, utility = information gain against travel cost, room_first);
- room coverage: a room counts once the robot has been inside it and turned
  on the spot; rooms come from segmenting the robot's map;
- attention requests accepted by priority, expiry and the detour budget
  (about 20 s each, a quarter of the run in total), never on stairs/terrain;
- stairs as a door: hints become candidates, confirmed on approach; the
  crossing starts only when this side has no reachable frontiers and its
  rooms are covered; SLAM mapping is paused while crossing;
- curtain: a portal used only with a fresh hint (< 1 s) at the line-up;
- terrain: reduced speed inside a hinted terrain cell;
- finishing: drive to the Drone Launch Area once exploration is complete or
  time runs short.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy import ndimage as ndi
from scipy.spatial import cKDTree

import arena as A
import rooms as R
import world as W

RES = A.RES


@dataclass
class Params:
    """Controller parameters (starting values)."""

    strategy: str = 'room_first'       # nearest | utility | room_first
    seg_method: str = 'wall_lines_aligned'
    speed_mps: float = 0.3
    terrain_speed_mps: float = 0.15
    turn_rps: float = 0.5
    min_frontier_m: float = 0.3
    utility_lambda: float = 0.5        # metres of frontier worth 1 m travel
    turn_clearance_m: float = 0.6
    detour_max_s: float = 20.0
    detour_budget_s: float = 150.0     # about a quarter of a 600 s run
    request_dwell_s: float = 2.0
    stairs_cross_s: float = 25.0
    curtain_push_mps: float = 0.15
    curtain_wait_s: float = 5.0
    push_curtain_for_points: bool = True
    room_turns: bool = True             # SPEC 7.3 turn on the spot
    visual_coverage: bool = True        # camera-coverage goals after frontiers
    visual_min_cells: int = 30
    max_second_looks: int = 2
    inspect_rooms: bool = True          # view small rooms from their opening
    room_max_m2: float = 1.5            # segments up to this size are booths
    inspect_cover_frac: float = 0.6     # share of a room the cameras must see
    inspect_near_m: float = 3.0         # room_first: inspect if this close
    seg_kw: dict = field(default_factory=dict)
    planner_radius_m: float = 0.3       # inflation radius (robot half-width + margin)
    planner_cell_m: float = 0.1
    curtain_lineup_m: float = 0.7       # line-up distance either side of a curtain
    visual_target: str = 'known'        # known | wall_front (printed images on walls)
    visual_tile_m: float = 1.5
    cell_cover_frac: float = 0.8        # visual_target 'cells': interior seen
    cell_face_frac: float = 0.8         # ... and wall faces read
    centre_turn_rad: float = 1.6        # turn at a cell centre to cover the rear blind sector
    known_grid: bool = False            # cell grid from the arena frame (v5.1), not estimated
    pass_centres: bool = False          # SPEC 7.3 v5.1: a cell counts once its centre is passed
    cell_reach_m: float = 0.25          # ... within this distance
    tof_enabled: bool = True            # front VL53L7CX (owner plan)
    # Terrain (assumptions): severity -> height variation (m) and the speed
    # the robot crosses it safely at.
    terrain_height: dict = field(default_factory=lambda: {
        'mild': 0.03, 'moderate': 0.07, 'severe': 0.12})
    terrain_safe_mps: dict = field(default_factory=lambda: {
        'mild': 0.25, 'moderate': 0.15, 'severe': 0.08})
    stumble_rate: float = 0.2           # per s, per unit of speed over safe
    debris_step_mps: float = 0.1        # step over known low debris this slowly
    stairs_heading_sd_deg: float = 6.0  # line-up heading error without ToF
    stairs_heading_sd_tof_deg: float = 1.5  # squared up with ToF columns
    stairs_max_heading_rad: float = 0.2  # abort above this (spec 2.7)
    stairs_extra_no_tof_s: float = 5.0  # exit judged by IMU pitch only
    cells_near_m: float = 0.0           # >0: cover cells this close before frontiers
    time_limit_s: float = 900.0
    finish_margin_s: float = 60.0
    replan_s: float = 3.0
    seg_period_s: float = 5.0
    dt: float = 0.5


@dataclass
class Log:
    """Run record for metrics and plots."""

    t: List[float] = field(default_factory=list)
    pose: List[Tuple[float, float, float]] = field(default_factory=list)
    state: List[str] = field(default_factory=list)
    known_free: List[int] = field(default_factory=list)
    turns: List[Tuple[float, float]] = field(default_factory=list)
    detours: List[Tuple[float, str, str, float]] = field(default_factory=list)
    events: List[Tuple[float, str]] = field(default_factory=list)
    decisions: List[Tuple[float, str, Tuple[float, float], str]] = field(
        default_factory=list)
    snapshots: List[Tuple[float, np.ndarray, Tuple[float, float, float],
                          Optional[np.ndarray]]] = field(default_factory=list)


class Mission:
    """The controller plus a tiny executor for its actions."""

    def __init__(self, arena: A.Arena, p: Params, seed: int = 0,
                 snapshot_every_s: float = 0.0) -> None:
        self.a = arena
        self.p = p
        self.mapper = W.Mapper(arena)
        self.per = W.Perception(arena, seed)
        self.plan = W.Planner(p.planner_radius_m, p.planner_cell_m)
        self.x, self.y, self.yaw = arena.start
        self.t = 0.0
        self.state = 'EXPLORING'
        self.action: Optional[dict] = None
        self.log = Log()
        self.snap_every = snapshot_every_s
        self._next_snap = 0.0
        self._next_replan = 0.0
        self._next_seg = 0.0
        self.labels = np.zeros(arena.grid.shape, np.int32)
        self.turn_points: List[Tuple[float, float]] = []
        self.stairs_cands: List[List[float]] = []    # [x, y, n]
        self.stairs_confirmed: Optional[Tuple[float, float]] = None
        self.stairs_done = False
        self.curtain: Optional[List[float]] = None   # [x, y, last_hint_t]
        self.curtain_done = False
        self.curtain_fail = 0
        self.terrain: Optional[Tuple[float, float]] = None
        self.dla: Optional[Tuple[float, float]] = None
        self.requests: Dict[int, W.Event] = {}
        self.detour_used = 0.0
        self.done = False
        self.reason = ''
        self._field = None
        self.reached_goals: List[Tuple[int, int]] = []
        self.cam_seen = np.zeros(arena.grid.shape, bool)
        self.face_seen = np.zeros(arena.grid.shape, bool)
        self.visual_tried: List[Tuple[float, float]] = []
        self.second_looks = 0
        self.inspect_tried: List[Tuple[float, float]] = []
        self.recoveries = 0
        self.cells_tried: Dict[Tuple[int, int], int] = {}
        self.passed_cells: set = set()
        self.rng = np.random.default_rng(seed + 2000)
        self.terrain_known: Dict[int, str] = {}
        self.terrain_hinted: set = set()
        self.terrains_passed: set = set()
        self.debris_known: set = set()
        self.tripped: set = set()
        self.stumbles = 0
        self.stairs_aborts = 0
        self._prev_yaw = self.yaw
        self.lattice = None

    # ---------------------------------------------------------------- events
    def _handle(self, ev: List[W.Event]) -> None:
        for e in ev:
            if e.kind == 'hint':
                if e.sub == 'stairs' and not self.stairs_done:
                    for c in self.stairs_cands:
                        if np.hypot(c[0] - e.x, c[1] - e.y) < 1.0:
                            c[0] += (e.x - c[0]) / (c[2] + 1)
                            c[1] += (e.y - c[1]) / (c[2] + 1)
                            c[2] += 1
                            break
                    else:
                        self.stairs_cands.append([e.x, e.y, 1])
                        self.log.events.append((self.t, 'stairs hint: candidate stored'))
                elif e.sub == 'curtain':
                    if self.curtain is None:
                        self.log.events.append((self.t, 'curtain hint'))
                        self.curtain = [e.x, e.y, e.t]
                    else:
                        self.curtain[2] = e.t
                elif e.sub == 'terrain':
                    i = self.terrain_at(e.x, e.y)
                    if i is None:
                        near = [(np.hypot(e.x - (r[0] + r[2]) / 2,
                                          e.y - (r[1] + r[3]) / 2), k)
                                for k, (r, _) in enumerate(self.a.terrains)]
                        i = min(near)[1] if near and min(near)[0] < 0.8 else None
                    if i is not None and i not in self.terrain_hinted:
                        self.terrain_hinted.add(i)
                        self.terrain = (e.x, e.y)
                        self.log.events.append((self.t, 'terrain hint'))
                elif e.sub == 'dla' and self.dla is None:
                    self.dla = (e.x, e.y)
                    self.log.events.append((self.t, 'DLA seen'))
            elif e.kind == 'attention':
                self.requests[e.request_id] = e
                self.log.events.append((self.t, f'{e.sub} request received'))
            elif e.kind == 'cancel':
                self.requests.pop(e.request_id, None)

    # ------------------------------------------------------------- map tools
    def _refresh_field(self):
        trav, known = self.plan.coarse(self.mapper.map)
        # The robot's own cell is always traversable (it is standing there).
        r, c = int(self.y / self.plan.cell), int(self.x / self.plan.cell)
        trav[max(r - 1, 0):r + 2, max(c - 1, 0):c + 2] = True
        g = self.plan.graph(trav)
        d, pred = self.plan.field(g, trav.shape, self.x, self.y)
        self._field = (trav, d, pred)
        return self._field

    def _frontiers(self):
        """Frontier clusters as (goal_rc, dist_m, size_m, fine_centroid)."""
        m = self.mapper.map
        free = m == 0
        unk = m == -1
        nb = ndi.binary_dilation(unk, structure=[[0, 1, 0], [1, 1, 1],
                                                 [0, 1, 0]])
        fr = free & nb
        lab, n = ndi.label(fr, structure=np.ones((3, 3)))
        trav, d, _ = self._field
        k = self.plan.k
        out = []
        for i, sl in enumerate(ndi.find_objects(lab), start=1):
            if sl is None:
                continue
            cells = np.argwhere(lab[sl] == i) + [sl[0].start, sl[1].start]
            size_m = len(cells) * RES
            if size_m < self.p.min_frontier_m:
                continue
            cr = cells[:, 0] // k
            cc = cells[:, 1] // k
            # Goal: the reachable coarse cell closest to the frontier
            # (ring by ring), ties broken by path distance from the robot.
            reach = trav & np.isfinite(d)
            seed = np.zeros_like(reach)
            seed[np.clip(cr, 0, seed.shape[0] - 1),
                 np.clip(cc, 0, seed.shape[1] - 1)] = True
            best = None
            ring = seed
            for _ in range(max(int(0.6 / self.plan.cell), 1)):
                hit = ring & reach
                if hit.any():
                    dd = np.where(hit, d, np.inf)
                    j = np.unravel_index(np.argmin(dd), dd.shape)
                    best = (j, dd[j])
                    break
                ring = ndi.binary_dilation(ring)
            near = max(int(round(0.3 / self.plan.cell)), 1)
            if best and any(abs(best[0][0] - g[0]) <= near and
                            abs(best[0][1] - g[1]) <= near
                            for g in self.reached_goals):
                continue
            if best:
                cy, cx = cells.mean(axis=0) * RES
                out.append((best[0], best[1], size_m, (cx, cy)))
        return out

    def _cell_goals(self):
        """Uncovered grid cells: (goal rc, dist, centre, key)."""
        if self.lattice is None:
            return []
        c, ox, oy = self.lattice
        m = self.mapper.map
        trav, d, _ = self._field
        reach = np.where(np.isfinite(d), trav, False)
        occ = m == 100
        front = (m == 0) & ndi.binary_dilation(occ)
        out = []
        h, w = m.shape
        ni = int((w * RES - ox) / c) + 1
        nj = int((h * RES - oy) / c) + 1
        for i in range(-1, ni):
            for j in range(-1, nj):
                key = (i, j)
                if self.cells_tried.get(key, 0) >= 2:
                    continue
                xa, ya = ox + i * c, oy + j * c
                if self.p.pass_centres:
                    # Goal is the centre itself; cells already passed and
                    # centres the robot cannot stand on are skipped.
                    if key in self.passed_cells:
                        continue
                    r0 = max(int(ya / RES), 0)
                    c0 = max(int(xa / RES), 0)
                    sub = m[r0:int((ya + c) / RES), c0:int((xa + c) / RES)]
                    if sub.size == 0 or (sub != -1).mean() < 0.15:
                        continue
                    cx, cy = xa + c / 2, ya + c / 2
                    rc = self.plan.nearest_trav(reach, cx, cy,
                                                max_m=self.p.cell_reach_m)
                    if rc is not None:
                        out.append((rc, d[rc], None, key,
                                    self.cells_tried.get(key, 0)))
                    continue
                r0, r1 = max(int(ya / RES) + 1, 0), min(int((ya + c) / RES), h)
                c0, c1 = max(int(xa / RES) + 1, 0), min(int((xa + c) / RES), w)
                if r1 - r0 < 4 or c1 - c0 < 4:
                    continue
                sub = m[r0:r1, c0:c1]
                # Count free cells and visible surfaces, not the hidden
                # inside of furniture.
                surf = (sub == 0) | ((sub == 100) &
                                     ndi.binary_dilation(sub == 0))
                known = surf
                if (sub != -1).mean() < 0.15 or known.sum() < 20:
                    continue
                seen = self.cam_seen[r0:r1, c0:c1][known].mean()
                fr = front[r0:r1, c0:c1]
                fs = self.face_seen[r0:r1, c0:c1]
                # Each walled side separately: an image may hang on any one.
                band = 3
                sides_ok = True
                for sl in ((slice(0, band), slice(None)),
                           (slice(-band, None), slice(None)),
                           (slice(None), slice(0, band)),
                           (slice(None), slice(-band, None))):
                    f = fr[sl]
                    if f.sum() >= 5 and fs[sl][f].mean() < self.p.cell_face_frac:
                        sides_ok = False
                if seen >= self.p.cell_cover_frac and sides_ok:
                    continue
                cx, cy = xa + c / 2, ya + c / 2
                rc = self.plan.nearest_trav(reach, cx, cy, max_m=0.2)
                if rc is None:
                    # Furniture or walls: look in from a reachable spot.
                    k = int(1.3 / self.plan.cell)
                    rr0, cc0 = int(cy / self.plan.cell), int(cx / self.plan.cell)
                    win = reach[max(rr0 - k, 0):rr0 + k + 1, max(cc0 - k, 0):cc0 + k + 1]
                    cand = np.argwhere(win) + [max(rr0 - k, 0), max(cc0 - k, 0)]
                    cand = sorted(cand.tolist(), key=lambda q: d[q[0], q[1]])
                    for q in cand[:400]:
                        vx = (q[1] + 0.5) * self.plan.cell
                        vy = (q[0] + 0.5) * self.plan.cell
                        dv = np.hypot(vx - cx, vy - cy)
                        kk = max(dv - 0.35, 0.0) / max(dv, 1e-6)
                        if dv <= 1.3 and W.visible(
                                occ, vx, vy, vx + (cx - vx) * kk,
                                vy + (cy - vy) * kk):
                            rc = (q[0], q[1])
                            break
                if rc is not None:
                    inside = np.hypot((rc[1] + 0.5) * self.plan.cell - cx,
                                      (rc[0] + 0.5) * self.plan.cell - cy) < 0.25
                    out.append((rc, d[rc], None if inside else (cx, cy), key,
                                self.cells_tried.get(key, 0)))
        return out

    def _cell_visit(self, g):
        """Go to a cell goal; a second visit turns all the way round.

        A periodic replan that picks the cell already being driven to is
        not a new attempt (it used to count, dropping far cells after two
        replans, about 6 s, before the robot arrived).
        """
        a = self.action
        tries = g[4]
        if not (a is not None and a.get('purpose') == 'inspect' and
                a.get('cell') == g[3]):
            tries += 1
            self.cells_tried[g[3]] = tries
        # pass_centres: a repeat visit means the centre was not reached, so
        # a full turn would not help.
        full = tries > 1 and not self.p.pass_centres
        turn = 2 * np.pi if full else self.p.centre_turn_rad
        self._goto(g[0], 'inspect', face=g[2], turn=turn, cell=g[3])

    def _segment(self):
        self.labels = R.METHODS[self.p.seg_method](self.mapper.map,
                                                   **self.p.seg_kw)
        if self.p.visual_target == 'cells':
            if self.p.known_grid and self.a.cell_pitch:
                # v5.1: the arena frame and cell_pitch_m give the grid.
                self.lattice = (self.a.cell_pitch, *self.a.cell_origin)
            else:
                self.lattice = R.lattice(self.mapper.map)

    def _room_covered(self, rid: int) -> bool:
        return any(R.room_of(self.labels, x, y) == rid
                   for x, y in self.turn_points)

    def _clearance_ok(self, x, y) -> bool:
        m = self.mapper.map
        rad = int(self.p.turn_clearance_m / RES)
        r, c = int(y / RES), int(x / RES)
        win = m[max(r - rad, 0):r + rad + 1, max(c - rad, 0):c + rad + 1]
        yy, xx = np.nonzero(win == 100)
        if win.size == 0:
            return False
        r0, c0 = min(r, rad), min(c, rad)
        return not ((yy - r0) ** 2 + (xx - c0) ** 2 <= rad ** 2).any()

    def _turn_spot(self, rid: int):
        """Reachable point of room rid with the most clearance."""
        trav, d, _ = self._field
        k = self.plan.k
        mask = self.labels == rid
        if not mask.any():
            return None
        free = self.mapper.map == 0
        import cv2
        dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5)
        dist = np.where(mask, dist, 0)
        h, w = trav.shape
        dist_c = dist[:h * k, :w * k].reshape(h, k, w, k).max(axis=(1, 3))
        cand = np.where(trav & np.isfinite(d), dist_c, -1)
        if cand.max() * RES < self.p.turn_clearance_m:
            return None
        # Among cells with near-maximal clearance, take the closest one.
        good = cand >= max(cand.max() * 0.7, self.p.turn_clearance_m / RES)
        dd = np.where(good, d, np.inf)
        j = np.unravel_index(np.argmin(dd), dd.shape)
        return j if np.isfinite(dd[j]) else None

    def _rc_xy(self, rc):
        return ((rc[1] + 0.5) * self.plan.cell, (rc[0] + 0.5) * self.plan.cell)

    def _goto(self, rc, purpose, **extra):
        _, _, pred = self._field
        wps = self.plan.path(pred, self._field[0].shape, rc)
        self.action = dict(kind='goto', wps=wps, purpose=purpose, goal=rc,
                           **extra)
        self.log.decisions.append((self.t, purpose, self._rc_xy(rc),
                                   extra.get('note', '')))

    # -------------------------------------------------------------- decisions
    def _time_left(self) -> float:
        return self.p.time_limit_s - self.t

    def _maybe_accept_request(self) -> bool:
        if self.state != 'EXPLORING' or self.in_terrain():
            return False
        live = [r for r in self.requests.values() if r.expires > self.t]
        self.requests = {r.request_id: r for r in live}
        live.sort(key=lambda r: -r.priority)
        for req in live:
            trav, d, _ = self._field
            rc = self.plan.nearest_trav(np.where(np.isfinite(d), trav, False),
                                        req.x, req.y, max_m=1.0)
            self.requests.pop(req.request_id)
            if rc is None:
                self.log.detours.append((self.t, req.sub, 'declined: no standoff', 0))
                continue
            est = 2 * d[rc] / self.p.speed_mps + self.p.request_dwell_s
            if est > self.p.detour_max_s:
                self.log.detours.append((self.t, req.sub, 'declined: too far', est))
                continue
            if self.detour_used + est > self.p.detour_budget_s:
                self.log.detours.append((self.t, req.sub, 'declined: budget', est))
                continue
            self.log.detours.append((self.t, req.sub, 'accepted', est))
            self.log.events.append((self.t, f'detour accepted ({req.sub}, about {est:.0f} s)'))
            self.state = 'APPROACHING'
            self._goto(rc, 'request', target=(req.x, req.y), t0=self.t)
            return True
        return False

    def terrain_at(self, x: float, y: float) -> Optional[int]:
        for i, ((x0, y0, x1, y1), _) in enumerate(self.a.terrains):
            if x0 <= x <= x1 and y0 <= y <= y1:
                return i
        return None

    def in_terrain(self) -> bool:
        return self.terrain_at(self.x, self.y) is not None

    def _classify(self, h: float) -> str:
        th = self.p.terrain_height
        if h < (th['mild'] + th['moderate']) / 2:
            return 'mild'
        if h < (th['moderate'] + th['severe']) / 2:
            return 'moderate'
        return 'severe'

    def _tof_update(self) -> None:
        """Read terrain severity and low debris in the ToF footprint."""
        occ = self.per.occ
        for i, ((x0, y0, x1, y1), sev) in enumerate(self.a.terrains):
            if i in self.terrain_known:
                continue
            pts = [((x0 + x1) / 2, (y0 + y1) / 2)] + \
                [(x0 + fx * (x1 - x0), y0 + fy * (y1 - y0))
                 for fx in (0.25, 0.75) for fy in (0.25, 0.75)]
            if any(W.tof_sees(occ, self.x, self.y, self.yaw, px, py)
                   for px, py in pts):
                h = self.p.terrain_height[sev] + self.rng.normal(0, W.TOF_NOISE_M)
                self.terrain_known[i] = self._classify(h)
                self.log.events.append(
                    (self.t, f'ToF: terrain {self.terrain_known[i]} ({h * 100:.0f} cm)'))
        for o in self.a.objects:
            if o.kind == 'debris' and o.oid not in self.debris_known and \
                    W.tof_sees(occ, self.x, self.y, self.yaw, o.x, o.y):
                self.debris_known.add(o.oid)
                self.log.events.append((self.t, 'ToF: low debris ahead'))

    def _speed_here(self) -> float:
        """Speed limit at the robot, with stumble and trip outcomes."""
        p = self.p
        v = p.speed_mps
        i = self.terrain_at(self.x, self.y)
        if i is not None:
            self.terrains_passed.add(i)
            true_sev = self.a.terrains[i][1]
            if i in self.terrain_known:
                v = p.terrain_safe_mps[self.terrain_known[i]]
            elif i in self.terrain_hinted:
                v = p.terrain_speed_mps
            safe = p.terrain_safe_mps[true_sev]
            if v > safe and self.rng.random() < min(
                    1.0, p.stumble_rate * p.dt * (v / safe - 1.0) * 4):
                self.stumbles += 1
                self.log.events.append((self.t, f'stumble on {true_sev} terrain'))
        for o in self.a.objects:
            if o.kind != 'debris' or \
                    np.hypot(o.x - self.x, o.y - self.y) > o.radius + 0.22:
                continue
            if o.oid in self.debris_known:
                v = min(v, p.debris_step_mps)
            elif v > p.debris_step_mps and o.oid not in self.tripped:
                self.tripped.add(o.oid)
                self.log.events.append((self.t, 'tripped on unseen low debris'))
        return v

    def _recover(self) -> bool:
        """Back out to open space when the robot has boxed itself in.

        Near booths the inflated walls can close round the robot's spot once
        they are fully mapped (Nav2 would need a recovery behaviour too).
        """
        trav, d, _ = self._field
        cell2 = self.plan.cell ** 2
        if np.isfinite(d).sum() * cell2 >= 0.3:
            return False
        lab, n = ndi.label(trav)
        if n == 0:
            return False
        sizes = ndi.sum(trav, lab, range(1, n + 1))
        big = np.isin(lab, 1 + np.flatnonzero(sizes * cell2 >= 2.0))
        # Only targets connected to the robot through free space (ignoring
        # inflation): never back out through a wall.
        k = self.plan.k
        mm = self.mapper.map
        hh, ww = trav.shape
        raw_free = ~(mm[:hh * k, :ww * k].reshape(hh, k, ww, k) == 100).any(
            axis=(1, 3))
        rl, _ = ndi.label(raw_free)
        r_, c_ = int(self.y / self.plan.cell), int(self.x / self.plan.cell)
        own = rl[min(r_, hh - 1), min(c_, ww - 1)]
        big &= (rl == own) if own > 0 else big
        rr, cc = np.nonzero(big)
        if len(rr) == 0:
            return False
        r0, c0 = self.y / self.plan.cell, self.x / self.plan.cell
        j = np.argmin((rr - r0) ** 2 + (cc - c0) ** 2)
        if np.hypot(rr[j] - r0, cc[j] - c0) * self.plan.cell > 1.5:
            return False
        tgt = ((cc[j] + 0.5) * self.plan.cell, (rr[j] + 0.5) * self.plan.cell)
        self.log.events.append((self.t, 'recovery'))
        self.recoveries += 1
        self.action = dict(kind='goto', wps=[tgt], purpose='recovery',
                           goal=(int(rr[j]), int(cc[j])))
        return True

    def _decide(self):
        self._refresh_field()
        if self._recover():
            return
        if self.t >= self._next_seg:
            self._segment()
            self._next_seg = self.t + self.p.seg_period_s
        if self._maybe_accept_request():
            return
        trav, d, _ = self._field
        # Finishing when time is short and the DLA is known.
        if self.dla and not self.state == 'FINISHING':
            rc = self.plan.nearest_trav(np.where(np.isfinite(d), trav, False),
                                        *self.dla, max_m=1.0)
            if rc is not None and \
                    d[rc] / self.p.speed_mps + self.p.finish_margin_s > \
                    self._time_left():
                self.state = 'FINISHING'
                self.log.events.append((self.t, 'finishing: time'))
                self._goto(rc, 'dla')
                return
        rid = R.room_of(self.labels, self.x, self.y)
        # Room coverage turn, opportunistic for all strategies.
        if self.p.room_turns and rid > 0 and not self._room_covered(rid) and \
                self._clearance_ok(self.x, self.y):
            self.action = dict(kind='turn', left=2 * np.pi)
            return
        if self.p.visual_target == 'cells' and self.p.cells_near_m > 0:
            near = [g for g in self._cell_goals() if g[1] <= self.p.cells_near_m]
            if near:
                g = min(near, key=lambda g: g[1])
                self._cell_visit(g)
                return
        if self.p.inspect_rooms and self.p.strategy == 'room_first':
            near = [t for t in self._inspect_targets()
                    if t[1] <= self.p.inspect_near_m]
            if near:
                t = min(near, key=lambda t: t[1])
                self.inspect_tried.append(t[2])
                self._goto(t[0], 'inspect', face=t[2])
                return
        fr = self._frontiers()
        if fr:
            goal, purpose = self._choose(fr, rid)
            if goal is not None:
                self._goto(goal, purpose, note=f'{len(fr)} frontiers')
                return
        if self.p.inspect_rooms:
            tg = self._inspect_targets()
            if tg:
                t = min(tg, key=lambda t: t[1])
                self.inspect_tried.append(t[2])
                self._goto(t[0], 'inspect', face=t[2])
                return
        # No lidar frontier: bring the cameras close to what they missed.
        if self.p.visual_coverage and self.p.visual_target == 'cells':
            cg = self._cell_goals()
            if cg:
                g = min(cg, key=lambda g: g[1])
                self._cell_visit(g)
                return
        elif self.p.visual_coverage:
            v = self._visual_goal()
            if v is not None:
                self._goto(v[0], 'visual', face=v[1])
                return
        # Then cover remaining rooms this side.
        for r in sorted(set(np.unique(self.labels)) - {0}):
            if self.p.room_turns and not self._room_covered(r):
                spot = self._turn_spot(r)
                if spot is not None:
                    self._goto(spot, 'room', room=r)
                    return
        # Portals: curtain (for points or exploration), then stairs.
        if self.curtain and (self._curtain_needed() or (
                not self.curtain_done and self.p.push_curtain_for_points)):
            line = self._curtain_lineup()
            if line is not None:
                self._goto(line[0], 'curtain', exit=line[1])
                return
        if not self.stairs_done:
            st = self._stairs_lineup()
            if st is not None:
                self._goto(st, 'stairs')
                return
        if self.dla:
            rc = self.plan.nearest_trav(np.where(np.isfinite(d), trav, False),
                                        *self.dla, max_m=1.0)
            if rc is not None:
                self.state = 'FINISHING'
                self.log.events.append((self.t, 'finishing: explored'))
                self._goto(rc, 'dla')
                return
        # Stuck before the stairs or the DLA: look again at every wall, closer
        # (missed hints are random; a closed room may hide a curtain).
        if self.second_looks < self.p.max_second_looks and not (
                self.stairs_done and self.dla):
            self.second_looks += 1
            self.log.events.append((self.t, f'second look {self.second_looks}'))
            self.visual_tried.clear()
            self.cam_seen[self.mapper.map == 100] = False
            self.face_seen[:] = False
            self.cells_tried.clear()
            self.curtain_fail = 0
            self._next_replan = self.t
            return
        self.done = True
        self.reason = 'nothing left to do (DLA unknown or unreachable)'

    def _choose(self, fr, rid):
        p = self.p
        if p.strategy == 'nearest':
            return min(fr, key=lambda f: f[1])[0], 'frontier'
        if p.strategy == 'utility':
            return max(fr, key=lambda f: min(f[2], 3.0) * p.utility_lambda * 2
                       - f[1])[0], 'frontier'
        # room_first: finish the current room (frontiers and its turn)
        # before leaving it; otherwise the nearest frontier.
        if rid > 0:
            same = [f for f in fr if R.room_of(self.labels, *self._rc_xy(f[0]))
                    == rid]
            if p.room_turns and not self._room_covered(rid):
                spot = self._turn_spot(rid)
                if spot is not None:
                    return spot, 'room'
            if same:
                return min(same, key=lambda f: f[1])[0], 'frontier'
        return min(fr, key=lambda f: f[1])[0], 'frontier'

    def _curtain_needed(self) -> bool:
        """True if the stairs or the DLA lie beyond the curtain from here."""
        if self.curtain_fail >= 3:
            return False
        trav, d, _ = self._field
        reach = np.where(np.isfinite(d), trav, False)
        # Same reachability tests as the actions that would use them.
        if not self.stairs_done and self.stairs_cands:
            return self._stairs_lineup() is None
        if self.stairs_done and self.dla:
            return self.plan.nearest_trav(reach, *self.dla, max_m=1.0) is None
        # Nothing known to aim for: the unexplored side may be beyond it.
        return self.curtain_done is False or self._unknown_beyond()

    def _unknown_beyond(self) -> bool:
        line = self._curtain_lineup()
        if line is None:
            return False
        ex, ey = line[1]
        r, c = int(ey / RES), int(ex / RES)
        win = self.mapper.map[max(r - 30, 0):r + 30, max(c - 30, 0):c + 30]
        return (win == -1).mean() > 0.2

    def _visual_goal(self):
        """Reachable spot near the best 1.5 m tile of cells the cameras missed."""
        m = self.mapper.map
        if self.p.visual_target == 'wall_front':
            # Free cells in front of walls and furniture: where printed images
            # and objects are read from.
            target = (m == 0) & ndi.binary_dilation(m == 100)
            missed = target & ~self.face_seen
        else:
            target = (m == 0) | (m == 100)
            missed = target & ~self.cam_seen
        tile = int(self.p.visual_tile_m / RES)
        h, w = missed.shape
        trav, d, _ = self._field
        reach = np.where(np.isfinite(d), trav, False)
        best = None
        for r0 in range(0, h, tile):
            for c0 in range(0, w, tile):
                part = missed[r0:r0 + tile, c0:c0 + tile]
                size = int(part.sum())
                if size < self.p.visual_min_cells:
                    continue
                rr, cc = np.nonzero(part)
                cy, cx = (rr.mean() + r0) * RES, (cc.mean() + c0) * RES
                if any(np.hypot(cx - a, cy - b) < 0.75
                       for a, b in self.visual_tried):
                    continue
                rc = self.plan.nearest_trav(reach, cx, cy, max_m=2.0)
                if rc is None:
                    continue
                cost = d[rc] - 0.02 * size * RES   # prefer near and large
                if best is None or cost < best[0]:
                    best = (cost, rc, (cx, cy))
        if best is None:
            return None
        self.visual_tried.append(best[2])
        return best[1], best[2]

    def _inspect_targets(self):
        """Small rooms not yet seen by the cameras: (viewpoint, dist, centre)."""
        trav, d, _ = self._field
        occ = self.mapper.map == 100
        max_cells = self.p.room_max_m2 / RES ** 2
        out = []
        for rid in np.unique(self.labels):
            if rid == 0:
                continue
            mask = self.labels == rid
            n = mask.sum()
            if n > max_cells or n < 40:
                continue
            if self.cam_seen[mask].mean() >= self.p.inspect_cover_frac:
                continue
            cx, cy = R.centroid(self.labels, rid)
            if any(np.hypot(cx - a, cy - b) < 0.3 for a, b in self.inspect_tried):
                continue
            # Reachable cell within 1.5 m with a line of sight to the centre.
            k = int(1.5 / self.plan.cell)
            r0, c0 = int(cy / self.plan.cell), int(cx / self.plan.cell)
            best = None
            for r in range(max(r0 - k, 0), min(r0 + k + 1, trav.shape[0])):
                for c in range(max(c0 - k, 0), min(c0 + k + 1, trav.shape[1])):
                    if not trav[r, c] or not np.isfinite(d[r, c]):
                        continue
                    # Keep clearance: no blocked cell next to the viewpoint.
                    if not trav[max(r - 1, 0):r + 2, max(c - 1, 0):c + 2].all():
                        continue
                    if (r - r0) ** 2 + (c - c0) ** 2 > k * k:
                        continue
                    if best is not None and d[r, c] >= best[1]:
                        continue
                    vx, vy = (c + 0.5) * self.plan.cell, (r + 0.5) * self.plan.cell
                    if W.visible(occ, vx, vy, cx, cy):
                        best = ((r, c), d[r, c])
            if best:
                out.append((best[0], best[1], (cx, cy), rid))
        return out

    def _stairs_lineup(self):
        trav, d, _ = self._field
        reach = np.where(np.isfinite(d), trav, False)
        # Confirm a candidate once close: the ToF / depth check succeeds if
        # the candidate is really at the bottom of the stairs.
        bottom = self.a.stairs_entry[0]
        for c in self.stairs_cands:
            rc = self.plan.nearest_trav(reach, c[0], c[1], max_m=1.2)
            if rc is None:
                continue
            if np.hypot(c[0] - bottom[0], c[1] - bottom[1]) < 1.0:
                return self.plan.nearest_trav(reach, *bottom, max_m=0.8) or rc
        return None

    def _curtain_lineup(self):
        """Line-up and exit points on either side of the curtain."""
        trav, d, _ = self._field
        reach = np.where(np.isfinite(d), trav, False)
        rr, cc = np.nonzero(self.a.curtain_cells)
        vertical = (rr.max() - rr.min()) > (cc.max() - cc.min())
        cx, cy = cc.mean() * RES, rr.mean() * RES
        q = self.p.curtain_lineup_m
        sides = [(cx - q, cy), (cx + q, cy)] if vertical else \
            [(cx, cy - q), (cx, cy + q)]
        for i, s in enumerate(sides):
            rc = self.plan.nearest_trav(reach, *s, max_m=0.4)
            if rc is not None:
                return rc, sides[1 - i]
        return None

    # -------------------------------------------------------------- executor
    def _move_toward(self, tx, ty, speed) -> bool:
        dx, dy = tx - self.x, ty - self.y
        dist = np.hypot(dx, dy)
        if dist < 1e-6:
            return True
        heading = np.arctan2(dy, dx)
        turn = abs(np.angle(np.exp(1j * (heading - self.yaw))))
        self.yaw = heading
        budget = speed * max(self.p.dt - turn / self.p.turn_rps * 0.5, 0.1)
        step = min(dist, budget)
        self.x += dx / dist * step
        self.y += dy / dist * step
        return step >= dist - 1e-6

    def _advance(self, wps, speed, lookahead_m: float = 0.3) -> None:
        """Walk along the waypoint list for one step of dt at speed.

        Planner waypoints are one grid cell apart (0.05-0.1 m). Moving at
        most one waypoint per step capped the robot at cell / dt (0.1 m/s
        on a 0.05 m grid) whatever speed_mps said, and charged turning time
        for every 45 degree grid kink. Like a path-following controller, aim
        at a point up to lookahead_m along the path and use the whole step.
        Heading changes cost half their turn time (turning while walking).
        """
        t_left = self.p.dt
        while wps and t_left > 1e-6:
            # Drop waypoints already passed: start from the nearest one.
            near = int(np.argmin([np.hypot(wx - self.x, wy - self.y)
                                  for wx, wy in wps]))
            del wps[:near]
            k = 0
            while k + 1 < len(wps) and np.hypot(
                    wps[k + 1][0] - self.x,
                    wps[k + 1][1] - self.y) <= lookahead_m:
                k += 1
            dx, dy = wps[k][0] - self.x, wps[k][1] - self.y
            dist = np.hypot(dx, dy)
            if dist < 1e-6:
                del wps[:k + 1]
                continue
            heading = np.arctan2(dy, dx)
            diff = np.angle(np.exp(1j * (heading - self.yaw)))
            turn_time = 0.5 * abs(diff) / self.p.turn_rps
            if turn_time >= t_left:
                # Not aligned this step: rotate as far as the step allows.
                self.yaw += np.sign(diff) * 2 * self.p.turn_rps * t_left
                break
            self.yaw = heading
            t_left -= turn_time
            step = min(dist, speed * t_left)
            self.x += dx / dist * step
            self.y += dy / dist * step
            t_left -= step / speed
            if step >= dist - 1e-6:
                del wps[:k + 1]

    def _execute(self):
        a = self.action
        p = self.p
        if a is None:
            return
        if a['kind'] == 'turn':
            self.yaw += p.turn_rps * p.dt
            a['left'] -= p.turn_rps * p.dt
            if a['left'] <= 0:
                if a.get('count', True):
                    self.turn_points.append((self.x, self.y))
                    self.log.turns.append((self.x, self.y))
                self.action = None
            return
        if a['kind'] == 'wait':
            a['left'] -= p.dt
            if a['kind'] == 'wait' and a.get('face'):
                self.yaw = np.arctan2(a['face'][1] - self.y,
                                      a['face'][0] - self.x)
            if a['left'] <= 0:
                self.action = None
                if self.state == 'APPROACHING':
                    self.detour_used += self.t - a['t0']
                    self.state = 'EXPLORING'
            return
        if a['kind'] == 'stairs':
            a['left'] -= p.dt
            if a['left'] <= 0:
                self.x, self.y = self.a.stairs_entry[1]
                self.mapper.paused = False
                self.stairs_done = True
                self.per.score.stairs_crossed = True
                self.state = 'EXPLORING'
                self.log.events.append((self.t, 'stairs crossed'))
                self.action = None
            return
        if a['kind'] == 'push':
            done = self._move_toward(*a['exit'], p.curtain_push_mps)
            if done:
                if not self.curtain_done:
                    self.per.score.curtains_passed += 1
                self.curtain_done = True
                self.state = 'EXPLORING'
                self.log.events.append((self.t, 'curtain passed'))
                self.action = None
            return
        if a['kind'] == 'curtain_wait':
            a['left'] -= p.dt
            cx, cy, last = self.curtain
            self.yaw = np.arctan2(cy - self.y, cx - self.x)
            if self.t - last < 1.0:
                self.log.events.append((self.t, 'fresh curtain hint: pushing through'))
                self.state = 'PUSHING_CURTAIN'
                self.action = dict(kind='push', exit=a['exit'])
            elif a['left'] <= 0:
                self.log.events.append((self.t, 'curtain: no fresh hint'))
                self.curtain_fail += 1
                self.action = None
            return
        # goto
        wps = a['wps']
        self._advance(wps, self._speed_here())
        if not wps:
            purpose = a['purpose']
            self.action = None
            if purpose == 'frontier':
                self.reached_goals.append(a['goal'])
            if purpose == 'request':
                self.action = dict(kind='wait', left=p.request_dwell_s,
                                   face=a['target'], t0=a['t0'])
            elif purpose == 'stairs':
                sd = p.stairs_heading_sd_tof_deg if p.tof_enabled else \
                    p.stairs_heading_sd_deg
                err = abs(self.rng.normal(0, np.radians(sd)))
                if err > p.stairs_max_heading_rad:
                    # Abort before climbing (spec 2.7); back off, line up again.
                    self.stairs_aborts += 1
                    self.log.events.append(
                        (self.t, f'stairs abort: heading error {np.degrees(err):.0f} deg'))
                    self.action = dict(kind='wait', left=8.0, t0=self.t)
                else:
                    self.log.events.append((self.t, 'stairs confirmed: crossing, SLAM paused'))
                    self.state = 'ON_STAIRS'
                    self.mapper.paused = True
                    extra = 0.0 if p.tof_enabled else p.stairs_extra_no_tof_s
                    self.action = dict(kind='stairs', left=p.stairs_cross_s + extra)
            elif purpose == 'curtain':
                self.log.events.append((self.t, 'curtain line-up: waiting for a fresh hint'))
                self.action = dict(kind='curtain_wait', left=p.curtain_wait_s,
                                   exit=a['exit'])
            elif purpose == 'inspect' and a.get('face') is None:
                # Standing in the cell: a short turn covers the cameras'
                # rear blind sector.
                self.action = dict(kind='turn',
                                   left=a.get('turn', p.centre_turn_rad),
                                   count=False)
            elif purpose == 'inspect':
                self.action = dict(kind='wait', left=1.5, face=a['face'],
                                   t0=self.t)
            elif purpose == 'visual':
                self.action = dict(kind='wait', left=1.0, face=a['face'],
                                   t0=self.t)
            elif purpose == 'room':
                self.action = dict(kind='turn', left=2 * np.pi)
            elif purpose == 'dla':
                self.per.score.completed = True
                self.done = True
                self.reason = 'reached DLA'

    # ------------------------------------------------------------------ run
    def run(self) -> 'Mission':
        p = self.p
        while not self.done and self.t < p.time_limit_s:
            self.mapper.update(self.x, self.y)
            if self.state not in ('ON_STAIRS', 'PUSHING_CURTAIN'):
                self.mapper.camera_cover(self.x, self.y, self.yaw,
                                         self.cam_seen, self.face_seen)
            if p.tof_enabled and self.state != 'ON_STAIRS':
                self._tof_update()
            yaw_rate = abs(np.angle(np.exp(1j * (self.yaw - self._prev_yaw)))) / p.dt
            self._prev_yaw = self.yaw
            self._handle(self.per.step(self.t, self.x, self.y, self.yaw,
                                       self.state, yaw_rate))
            busy = self.action is not None and \
                self.action['kind'] in ('turn', 'wait', 'stairs', 'push',
                                        'curtain_wait')
            committed = self.action is not None and \
                self.action.get('purpose') in ('request', 'stairs', 'curtain',
                                               'dla', 'room')
            if not busy and (self.action is None or
                             (not committed and self.t >= self._next_replan)):
                self._decide()
                self._next_replan = self.t + p.replan_s
            if self.done:
                break
            self._execute()
            self.t += p.dt
            self.log.t.append(self.t)
            self.log.pose.append((self.x, self.y, self.yaw))
            if self.p.pass_centres and self.lattice is not None:
                c, ox, oy = self.lattice
                i, j = int((self.x - ox) // c), int((self.y - oy) // c)
                if np.hypot(self.x - ox - (i + 0.5) * c,
                            self.y - oy - (j + 0.5) * c) <= self.p.cell_reach_m:
                    self.passed_cells.add((i, j))
            self.log.state.append(self.state)
            self.log.known_free.append(int((self.mapper.map == 0).sum()))
            if self.snap_every and self.t >= self._next_snap:
                self.log.snapshots.append((self.t, self.mapper.map.copy(),
                                           (self.x, self.y, self.yaw),
                                           self.labels.copy()))
                self._next_snap = self.t + self.snap_every
        if not self.done:
            self.reason = 'time limit'
        return self

    def _wall_crossings(self) -> int:
        """Steps whose straight segment passes through a true wall."""
        g = self.a.grid
        solid = (g == A.WALL) | (g == A.FURN)
        poses = np.array(self.log.pose)
        states = self.log.state
        n = 0
        for i in range(1, len(poses)):
            if states[i] in ('ON_STAIRS', 'PUSHING_CURTAIN') or \
                    states[i - 1] in ('ON_STAIRS', 'PUSHING_CURTAIN'):
                continue
            (x0, y0), (x1, y1) = poses[i - 1, :2], poses[i, :2]
            if np.hypot(x1 - x0, y1 - y0) > 1.0:
                continue      # stairs exit jump
            if not W.visible(solid, x0, y0, x1, y1):
                n += 1
        return n

    # --------------------------------------------------------------- metrics
    def metrics(self) -> Dict[str, float]:
        a = self.a
        truth_free = (a.grid == A.FREE)
        known = (self.mapper.map == 0) & truth_free
        truth_rooms = [r for r in a.room_types if (a.rooms == r).sum() > 20]
        covered = {int(a.rooms[int(y / RES), int(x / RES)])
                   for x, y in self.turn_points}
        props = {o.room: o.oid for o in a.objects if o.kind == 'prop'}
        seen_rooms = [r for r in truth_rooms
                      if props.get(r) in self.per.seen_ids]
        viewed = [r for r in truth_rooms
                  if self.cam_seen[a.rooms == r].mean() >= 0.6]
        s = self.per.score
        hazards = [o for o in a.objects if o.kind == 'hazard']
        correct_hazard = hazards[0].oid if hazards else -1
        n_surv = sum(o.kind == 'survivor' for o in a.objects)
        n_qr = sum(o.kind == 'qr' for o in a.objects)
        points = (10 * len(s.survivors) + 5 * len(s.qr) +
                  10 * len(s.rooms_typed) +
                  10 * (correct_hazard in s.hazards) +
                  5 * len(self.terrains_passed) + 20 * s.stairs_crossed +
                  10 * s.curtains_passed)
        acc = [d for d in self.log.detours if d[2] == 'accepted']
        dec = [d for d in self.log.detours if d[2] != 'accepted']
        valid = self.mapper.map == 0
        seg = R.score(self.labels, a.rooms, valid & truth_free)
        return {
            'time_s': self.t,
            'completed': float(s.completed),
            'reason': self.reason,
            'explored_frac': known.sum() / truth_free.sum(),
            'rooms_covered': len(covered & set(truth_rooms)),
            'rooms_viewed': len(viewed),
            'rooms_seen': len(seen_rooms),
            'rooms_total': len(truth_rooms),
            'survivors': len(s.survivors), 'survivors_total': n_surv,
            'qr': len(s.qr), 'qr_total': n_qr,
            'rooms_typed': len(s.rooms_typed),
            'hazard_correct': float(correct_hazard in s.hazards),
            'terrain': len(self.terrains_passed),
            'stumbles': self.stumbles,
            'trips': len(self.tripped),
            'stairs_aborts': self.stairs_aborts,
            'stairs': float(s.stairs_crossed),
            'curtains': s.curtains_passed,
            'detours_accepted': len(acc), 'detours_declined': len(dec),
            'detour_time_s': self.detour_used,
            'points': points,
            'path_m': float(np.sum(np.hypot(*np.diff(
                np.array(self.log.pose)[:, :2], axis=0).T))) if len(
                self.log.pose) > 1 else 0.0,
            'seg_miou': seg['miou'],
            'recoveries': self.recoveries,
            'wall_crossings': self._wall_crossings(),
            # Booklet v5.1 navigation points (p. 16): terrain 5 each,
            # stairs 20, curtain 15, autonomous stop in the final cell 10.
            'nav_points_v51': (5 * len(self.terrains_passed) +
                               20 * s.stairs_crossed +
                               15 * min(s.curtains_passed, 1) +
                               10 * s.completed),
            **self._cells_passed(),
        }

    def _cells_passed(self, reach_m: float = 0.25) -> Dict[str, float]:
        """SPEC 7.3 cell coverage: share of open cells whose centre the
        robot passed within reach_m. Cells whose centre is not free floor
        (stairs, furniture) are not counted."""
        a = self.a
        if not a.cell_pitch or len(self.log.pose) < 2:
            return {}
        c, (ox, oy), (nx, ny) = a.cell_pitch, a.cell_origin, a.cell_shape
        ii, jj = np.meshgrid(np.arange(nx), np.arange(ny), indexing='ij')
        cx = (ox + (ii + 0.5) * c).ravel()
        cy = (oy + (jj + 0.5) * c).ravel()
        open_ = a.grid[(cy / RES).astype(int), (cx / RES).astype(int)] == A.FREE
        cx, cy = cx[open_], cy[open_]
        pose = np.array(self.log.pose)[:, :2]
        # Densify the track so 0.5 s steps cannot jump over a centre.
        seg = np.diff(pose, axis=0)
        n = np.maximum(np.ceil(np.hypot(*seg.T) / 0.05), 1).astype(int)
        pts = np.vstack([pose[:-1][k] + seg[k] * np.linspace(0, 1, n[k],
                         endpoint=False)[:, None] for k in range(len(seg))])
        d = cKDTree(pts).query(np.c_[cx, cy])[0]
        return {'cells_open': float(len(cx)),
                'cells_passed_frac': float((d <= reach_m).mean())}
