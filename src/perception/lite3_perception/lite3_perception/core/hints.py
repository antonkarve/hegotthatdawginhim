"""
Hints and attention requests (spec 10.6, 10.7).

ROS-free.

HintTracker turns located stairs, terrain and curtain detections into hints.
A physical feature is keyed by its kind and cells (stairs and terrain: the
cell; curtain: the unordered near/far pair; stairs only from
stairs_cameras, moved stairs_depth_bias_m away from the camera before
snapping, spec 8.3), which gives it a stable
hint_id across cameras and republishes. A feature is hinted once it is
persistent (persist_frames detections within persist_window_s), at most
hint_rate_hz, stamped with the newest frame that saw it. Curtain detections
below curtain_hint_min_score and terrain detections below
terrain_hint_min_score do not count.

Requests issues SECOND_VIEW requests for cells left with votes but no
resolved scene, and APPROACH requests (fed from P8, when the detector has a
qr_code class), with ids, expiry and cancellation.
"""

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Sequence, Tuple

from lite3_perception.core.cells import (
    cell_centre, curtain_pair, snap, terrain_cell)

Cell = Tuple[int, int]
KINDS = ('curtain', 'stairs', 'uneven_terrain')


@dataclass(frozen=True)
class FeatureSighting:
    """One located detection of a feature class (arena frame)."""

    t: float                          # image stamp
    kind: str                         # curtain | stairs | uneven_terrain
    score: float
    position: Optional[Tuple[float, float, float]]   # lidar
    camera: Tuple[float, float, float]
    floor: Optional[Tuple[float, float, float]] = None   # floor-ray hit
    camera_name: str = ''             # front | left | right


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
    hits: Deque[float] = field(default_factory=deque)
    last_sent: float = -math.inf
    newest: float = -math.inf
    score: float = 0.0
    position: Tuple[float, float] = (0.0, 0.0)
    near: Cell = (0, 0)
    far: Cell = (0, 0)


class HintTracker:
    """Persistent features and their hints."""

    def __init__(self, pitch: float, persist_frames: int,
                 persist_window_s: float, hint_rate_hz: float,
                 curtain_min_score: float, corner_ambiguity_m: float,
                 stairs_cameras: Sequence[str] = (),
                 stairs_depth_bias_m: float = 0.0,
                 terrain_min_score: float = 0.0) -> None:
        """
        Set the rules.

        persist_frames: located sightings of one feature, from any camera,
        within persist_window_s before it is hinted.

        stairs_cameras: cameras whose stairs sightings count (empty: all).
        stairs_depth_bias_m: a stairs point is moved this far away from the
        camera before snapping, since the nearest lidar cluster is the
        first step's front edge, on the boundary with the cell before.
        terrain_min_score: uneven_terrain sightings below it do not count.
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
        if s.kind == 'uneven_terrain':
            if s.floor is None or s.score < self.terrain_min:
                return None
            cell = terrain_cell(s.floor, self.pitch)
            return (('uneven_terrain', cell), cell, cell,
                    cell_centre(cell[0], cell[1], self.pitch))
        return None

    def add(self, s: FeatureSighting, now: float) -> Optional[HintOut]:
        """Count a sighting; return a hint if one is due now."""
        placed = self._place(s)
        if placed is None:
            return None
        key, near, far, position = placed
        f = self._features.get(key)
        if f is None:
            f = self._features[key] = _Feature(self._next_id)
            self._next_id += 1
        f.hits.append(s.t)
        while f.hits and f.hits[0] < s.t - self.window:
            f.hits.popleft()
        if s.t >= f.newest:
            f.newest = s.t
            f.near, f.far, f.position, f.score = near, far, position, s.score
        if len(f.hits) < self.persist or now - f.last_sent < self.period:
            return None
        f.last_sent = now
        return HintOut(f.hint_id, key[0], f.near, f.far, f.position,
                       f.newest, max(0.0, min(1.0, f.score)))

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
