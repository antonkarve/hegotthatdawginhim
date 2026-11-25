"""
Hints and attention requests (spec 10.6, 10.7).

ROS-free.

HintTracker turns located stairs, terrain, slots, curtain and final-cell
tape detections into hints.
A physical feature is keyed by its kind and cells (stairs and terrain: the
cell; curtain: the unordered near/far pair; stairs only from
stairs_cameras, moved stairs_depth_bias_m away from the camera before
snapping, spec 8.3), which gives it a stable
hint_id across cameras and republishes. A feature is hinted once it is
persistent (persist_frames detections within persist_window_s), at most
hint_rate_hz, stamped with the newest frame that saw it. Curtain detections
below curtain_hint_min_score and terrain detections below
terrain_hint_min_score do not count. Slots are placed as terrain (spec 8.4).
The final-cell tape (spec 8.6) is placed on a cell boundary from its floor
midpoint, as a curtain; it has its own score floor and persistence, and
once hinted it stays hinted: due() republishes it at hint_rate_hz after it
leaves the view, because the tape drops below the front camera before the
robot reaches it.

Requests issues SECOND_VIEW requests for cells left with votes but no
resolved scene, and APPROACH requests (fed from P8, when the detector has a
qr_code class), with ids, expiry and cancellation.
"""

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Sequence, Tuple

from lite3_perception.core.cells import (
    boundary_pair, cell_centre, curtain_pair, snap, terrain_cell)

Cell = Tuple[int, int]
KINDS = ('curtain', 'stairs', 'uneven_terrain', 'slots', 'final_tape')
TERRAIN_KINDS = ('uneven_terrain', 'slots')


@dataclass(frozen=True)
class FeatureSighting:
    """One located detection of a feature class (arena frame)."""

    t: float                          # image stamp
    kind: str                         # one of KINDS
    score: float
    position: Optional[Tuple[float, float, float]]   # lidar
    camera: Tuple[float, float, float]
    floor: Optional[Tuple[float, float, float]] = None   # floor-ray hit
    camera_name: str = ''             # front | left | right
    floor_yaw: Optional[float] = None   # floor lines: arena direction, rad


@dataclass(frozen=True)
class HintOut:
    """A hint to publish."""

    hint_id: int
    kind: str
    near: Cell
    far: Cell
    position: Tuple[float, float]
    stamp: float
    confidence: float


@dataclass
class _Feature:
    hint_id: int
    kind: str
    hits: Deque[float] = field(default_factory=deque)
    last_sent: float = -math.inf
    newest: float = -math.inf
    score: float = 0.0
    position: Tuple[float, float] = (0.0, 0.0)
    near: Cell = (0, 0)
    far: Cell = (0, 0)
    votes: Dict[str, int] = field(default_factory=dict)   # terrain: per kind


class HintTracker:
    """Persistent features and their hints."""

    def __init__(self, pitch: float, persist_frames: int,
                 persist_window_s: float, hint_rate_hz: float,
                 curtain_min_score: float, corner_ambiguity_m: float,
                 stairs_cameras: Sequence[str] = (),
                 stairs_depth_bias_m: float = 0.0,
                 terrain_min_score: float = 0.0,
                 slots_min_score: Optional[float] = None,
                 tape_min_score: float = 0.0,
                 tape_persist_frames: Optional[int] = None,
                 sticky_kinds: Sequence[str] = ('final_tape',)) -> None:
        """
        Set the rules.

        persist_frames: located sightings of one feature, from any camera,
        within persist_window_s before it is hinted.

        stairs_cameras: cameras whose stairs sightings count (empty: all).
        stairs_depth_bias_m: a stairs point is moved this far away from the
        camera before snapping, since the nearest lidar cluster is the
        first step's front edge, on the boundary with the cell before.
        terrain_min_score: uneven_terrain sightings below it do not count.
        slots_min_score: the same for slots (None: terrain_min_score).
        tape_min_score, tape_persist_frames: the final-cell tape's score
        floor and persistence (None: persist_frames).
        sticky_kinds: kinds republished by due() once hinted.
        """
        self.pitch = pitch
        self.persist = persist_frames
        self.window = persist_window_s
        self.period = 1.0 / hint_rate_hz if hint_rate_hz > 0 else math.inf
        self.curtain_min = curtain_min_score
        self.corner = corner_ambiguity_m
        self.stairs_cameras = tuple(stairs_cameras)
        self.stairs_bias = stairs_depth_bias_m
        self.terrain_min = terrain_min_score
        self.slots_min = terrain_min_score if slots_min_score is None \
            else slots_min_score
        self.tape_min = tape_min_score
        self.tape_persist = persist_frames if tape_persist_frames is None \
            else tape_persist_frames
        self.sticky = frozenset(sticky_kinds)
        self._features: Dict[tuple, _Feature] = {}
        self._next_id = 1

    def _place(self, s: FeatureSighting):
        """(key, near, far, position) of a sighting, or None."""
        if s.kind == 'curtain':
            if s.position is None or s.score < self.curtain_min:
                return None
            pair = curtain_pair(s.position, s.camera, self.pitch, self.corner)
            key = ('curtain', tuple(sorted((pair.near, pair.far))))
            return key, pair.near, pair.far, pair.midpoint
        if s.kind == 'stairs':
            if s.position is None or (self.stairs_cameras and
                                      s.camera_name not in self.stairs_cameras):
                return None
            dx = s.position[0] - s.camera[0]
            dy = s.position[1] - s.camera[1]
            d = math.hypot(dx, dy)
            k = self.stairs_bias / d if d > 0 else 0.0
            cell = snap((s.position[0] + k * dx, s.position[1] + k * dy),
                        self.pitch)
            where = s.floor or s.position
            return ('stairs', cell), cell, cell, (where[0], where[1])
        if s.kind in TERRAIN_KINDS:
            floor_score = self.terrain_min if s.kind == 'uneven_terrain' \
                else self.slots_min
            if s.floor is None or s.score < floor_score:
                return None
            cell = terrain_cell(s.floor, self.pitch)
            # One feature per terrain cell, whichever terrain kind sees it:
            # its kind is the majority of its sightings (add()), so a slots
            # cell partly seen as uneven_terrain gets one hint, not two.
            return (('terrain', cell), cell, cell,
                    cell_centre(cell[0], cell[1], self.pitch))
        if s.kind == 'final_tape':
            if s.floor is None or s.score < self.tape_min:
                return None
            if s.floor_yaw is not None and math.isfinite(s.floor_yaw):
                # A line along y lies on a boundary x = const, and so on.
                across_x = abs(math.sin(s.floor_yaw)) >= \
                    abs(math.cos(s.floor_yaw))
                # The side is taken from where the camera looks from, not
                # from the camera against the snapped boundary: the robot
                # may stand within centimetres of the boundary.
                back = (s.floor[0] + 10.0 * (s.camera[0] - s.floor[0]),
                        s.floor[1] + 10.0 * (s.camera[1] - s.floor[1]))
                pair = boundary_pair(s.floor, back, self.pitch, across_x)
            else:
                pair = curtain_pair(s.floor, s.camera, self.pitch,
                                    self.corner)
            key = ('final_tape', tuple(sorted((pair.near, pair.far))))
            # The measured midpoint, not the snapped boundary: it shares the
            # robot's map error, so a stop relative to it holds under drift.
            return key, pair.near, pair.far, (s.floor[0], s.floor[1])
        return None

    def add(self, s: FeatureSighting, now: float) -> Optional[HintOut]:
        """Count a sighting; return a hint if one is due now."""
        placed = self._place(s)
        if placed is None:
            return None
        key, near, far, position = placed
        f = self._features.get(key)
        if f is None:
            f = self._features[key] = _Feature(self._next_id, s.kind)
            self._next_id += 1
        if s.kind in TERRAIN_KINDS:
            f.votes[s.kind] = f.votes.get(s.kind, 0) + 1
            lead = max(f.votes, key=lambda k: (f.votes[k], k == f.kind))
            f.kind = lead                     # a tie keeps the current kind
        f.hits.append(s.t)
        while f.hits and f.hits[0] < s.t - self.window:
            f.hits.popleft()
        if s.t >= f.newest:
            f.newest = s.t
            f.near, f.far, f.position, f.score = near, far, position, s.score
        need = self.tape_persist if f.kind == 'final_tape' else self.persist
        if len(f.hits) < need or now - f.last_sent < self.period:
            return None
        return self._send(f, now)

    def _send(self, f: _Feature, now: float) -> HintOut:
        f.last_sent = now
        return HintOut(f.hint_id, f.kind, f.near, f.far, f.position,
                       f.newest, max(0.0, min(1.0, f.score)))

    def due(self, now: float) -> List[HintOut]:
        """Republish sticky features already hinted, at most hint_rate_hz."""
        return [self._send(f, now) for f in self._features.values()
                if f.kind in self.sticky and math.isfinite(f.last_sent)
                and now - f.last_sent >= self.period]

    @property
    def count(self) -> int:
        """Features seen so far."""
        return len(self._features)


@dataclass
class Request:
    """An attention request (contract AttentionRequest)."""

    request_id: int
    kind: str                         # second_view | approach
    cell: Cell
    priority: int
    expires: float
    point: Optional[Tuple[float, float, float]] = None
    cancel: bool = False
    reason: str = ''


class Requests:
    """
    Attention requests with ids, expiry and cancellation (10.7).

    At most one live request per (kind, cell). An expired request is
    resent once, never more; satisfied() cancels a live one. A kind may
    carry a suffix after ':' (blind_view:left); its priority is the base
    kind's.
    """

    def __init__(self, ttl_s: float, approach_priority: int,
                 second_view_priority: int,
                 blind_view_priority: Optional[int] = None) -> None:
        """Set expiry and priorities."""
        self.ttl = ttl_s
        self.priority = {'approach': approach_priority,
                         'second_view': second_view_priority}
        if blind_view_priority is not None:
            self.priority['blind_view'] = blind_view_priority
        self.live: Dict[Tuple[str, Cell], Request] = {}
        self._sends: Dict[Tuple[str, Cell], int] = {}
        self._next_id = 1

    def ask(self, kind: str, cell: Cell, now: float, reason: str = '',
            point=None) -> Optional[Request]:
        """Issue a request unless one is live or it was sent twice."""
        key = (kind, tuple(cell))
        live = self.live.get(key)
        if live is not None and live.expires > now:
            return None
        if self._sends.get(key, 0) >= 2:
            return None
        self._sends[key] = self._sends.get(key, 0) + 1
        priority = self.priority[kind.split(':', 1)[0]]
        req = Request(self._next_id, kind, tuple(cell), priority,
                      now + self.ttl, point, False, reason)
        self._next_id += 1
        self.live[key] = req
        return req

    def satisfied(self, kind: str, cell: Cell) -> Optional[Request]:
        """Cancel the live request for (kind, cell); return the cancel."""
        req = self.live.pop((kind, tuple(cell)), None)
        if req is None:
            return None
        return Request(req.request_id, kind, req.cell, req.priority,
                       req.expires, req.point, True, 'satisfied')

    def expire(self, now: float) -> List[Request]:
        """Drop expired requests (they are not cancelled: they lapsed)."""
        gone = [k for k, r in self.live.items() if r.expires <= now]
        return [self.live.pop(k) for k in gone]


def second_view_cells(cells_with_votes: Sequence[Cell],
                      unresolved: Sequence[Cell], robot_cell: Cell
                      ) -> List[Cell]:
    """Cells with votes, no resolved scene, and not where the robot is."""
    u = set(map(tuple, unresolved))
    return [tuple(c) for c in cells_with_votes
            if tuple(c) in u and tuple(c) != tuple(robot_cell)]
