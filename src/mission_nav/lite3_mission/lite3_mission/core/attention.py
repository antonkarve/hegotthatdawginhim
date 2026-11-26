"""
Accepting or declining perception's attention requests (docs/SPEC.md 7.3).

ROS-free. Rules, in order:

- a cancel withdraws a queued request, or ends the active detour;
- expired requests, requests without a target cell and unknown types are
  declined;
- requests are accepted only while EXPLORING (never on stairs, terrain, the
  curtain, paused or manual); while APPROACHING they are queued;
- the estimated detour (there and back, straight-line distance times
  detour_path_factor, at nominal_speed_mps) must be at most detour_max_s and
  fit the remaining budget (detour_budget_fraction x expected_run_s);
- one detour at a time: APPROACH ranks above SECOND_VIEW, then the request's
  priority field; queued requests are re-checked when the detour ends.

The measured detour time, not the estimate, is charged to the budget. A
running detour is also ended once its measured time reaches detour_max_s or
the remaining budget (active_overrun), so a detour that Nav2 struggles with
cannot use more than the limits the estimate was checked against.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, Optional, Tuple

from lite3_mission.core.states import ContractState as S

APPROACH, SECOND_VIEW = 1, 2
ACCEPT, DECLINE, QUEUE, CANCEL_ACTIVE, CANCEL_QUEUED = (
    'accept', 'decline', 'queue', 'cancel_active', 'cancel_queued')
_TYPE_RANK = {APPROACH: 2, SECOND_VIEW: 1}

Point = Tuple[float, float]


@dataclass(frozen=True)
class Request:
    """An AttentionRequest in plain types; positions in the arena frame."""

    request_id: int
    type: int
    cancel: bool
    has_target: bool
    cell: Tuple[int, int]
    has_point: bool
    point: Point
    priority: int
    expires_s: float
    reason: str = ''

    def rank(self) -> Tuple[int, int]:
        """Return the ordering key: type first, then the priority field."""
        return _TYPE_RANK.get(self.type, 0), self.priority


@dataclass(frozen=True)
class AttentionParams:
    """Detour limits (SPEC 7.3) and the estimate's assumptions."""

    detour_max_s: float
    detour_budget_fraction: float
    expected_run_s: float
    detour_path_factor: float
    nominal_speed_mps: float
    approach_distance_m: float      # stand-off from a target point (QR)
    pitch: float

    @property
    def budget_s(self) -> float:
        """Return the total detour budget."""
        return self.detour_budget_fraction * self.expected_run_s


@dataclass
class Decision:
    """What to do with a request, and why."""

    action: str
    reason: str
    request: Optional[Request] = None


@dataclass
class AttentionPolicy:
    """Detour bookkeeping across requests."""

    params: AttentionParams
    used_s: float = 0.0
    active: Optional[Request] = None
    active_since_s: Optional[float] = None
    queued: Dict[int, Request] = field(default_factory=dict)

    def target(self, req: Request) -> Point:
        """Return the arena point a request's detour heads for."""
        if req.has_point:
            return req.point
        return req.cell[0] * self.params.pitch, req.cell[1] * self.params.pitch

    def estimate_s(self, req: Request, robot: Point) -> float:
        """Return the estimated detour time from the robot's position."""
        tx, ty = self.target(req)
        d = math.hypot(tx - robot[0], ty - robot[1])
        p = self.params
        return 2.0 * d * p.detour_path_factor / p.nominal_speed_mps

    def offer(self, req: Request, now_s: float, robot: Point,
              state: S) -> Decision:
        """Decide on a new request (or a cancel)."""
        if req.cancel:
            if self.active and self.active.request_id == req.request_id:
                return Decision(CANCEL_ACTIVE, 'cancelled', self.active)
            if self.queued.pop(req.request_id, None) is not None:
                return Decision(CANCEL_QUEUED, 'cancelled', req)
            return Decision(DECLINE, 'cancel of unknown request', req)
        reason = self._check(req, now_s, robot, state)
        if reason:
            return Decision(DECLINE, reason, req)
        if self.active is not None or state == S.APPROACHING:
            self.queued[req.request_id] = req
            return Decision(QUEUE, 'detour in progress', req)
        return self._accept(req, now_s)

    def next_queued(self, now_s: float, robot: Point,
                    state: S) -> Optional[Decision]:
        """After a detour, accept the best queued request that still fits."""
        if self.active is not None:
            return None
        for req in sorted(self.queued.values(), key=Request.rank,
                          reverse=True):
            del self.queued[req.request_id]
            if not self._check(req, now_s, robot, state):
                return self._accept(req, now_s)
        return None

    def drop_queued(self) -> int:
        """Forget every queued request; return how many there were."""
        n = len(self.queued)
        self.queued.clear()
        return n

    def end_active(self, now_s: float) -> Optional[Request]:
        """End the active detour and charge its measured time."""
        req = self.active
        if req is not None and self.active_since_s is not None:
            self.used_s += max(0.0, now_s - self.active_since_s)
        self.active = None
        self.active_since_s = None
        return req

    def active_expired(self, now_s: float) -> bool:
        """Return whether the active request has expired."""
        return self.active is not None and now_s >= self.active.expires_s

    def active_overrun(self, now_s: float) -> str:
        """Return why the active detour must end now, or '' if it may run."""
        if self.active is None or self.active_since_s is None:
            return ''
        elapsed = max(0.0, now_s - self.active_since_s)
        if elapsed >= self.params.detour_max_s:
            return f'detour ran {elapsed:.0f} s (max ' \
                f'{self.params.detour_max_s:.0f} s)'
        if self.used_s + elapsed >= self.params.budget_s:
            return 'detour budget used up'
        return ''

    def remaining_s(self) -> float:
        """Return the unused detour budget."""
        return max(0.0, self.params.budget_s - self.used_s)

    def _check(self, req: Request, now_s: float, robot: Point,
               state: S) -> str:
        if req.type not in _TYPE_RANK:
            return f'unknown type {req.type}'
        if not req.has_target:
            return 'no target cell'
        if now_s >= req.expires_s:
            return 'expired'
        if state not in (S.EXPLORING, S.APPROACHING):
            return f'state {state.name}'
        est = self.estimate_s(req, robot)
        if est > self.params.detour_max_s:
            return f'detour {est:.0f} s over {self.params.detour_max_s:.0f} s'
        if est > self.remaining_s():
            return f'budget: {self.remaining_s():.0f} s left'
        return ''

    def _accept(self, req: Request, now_s: float) -> Decision:
        self.active = req
        self.active_since_s = now_s
        return Decision(ACCEPT, 'accepted', req)

    def approach_pose(self, req: Request, robot: Point) -> Tuple[float, float,
                                                                 float]:
        """
        Return the arena goal pose (x, y, yaw) for a detour.

        With a target point (a QR code on a wall), stand approach_distance_m
        from it towards the cell centre, never past the centre, and face it;
        otherwise go to the cell centre facing along the approach.
        """
        p = self.params
        cx, cy = req.cell[0] * p.pitch, req.cell[1] * p.pitch
        if req.has_point:
            px, py = req.point
            dx, dy = cx - px, cy - py
            d = math.hypot(dx, dy)
            if d < 1e-6:
                dx, dy = robot[0] - px, robot[1] - py
                d = max(math.hypot(dx, dy), 1e-6)
            k = min(p.approach_distance_m, d) / d
            gx, gy = px + dx * k, py + dy * k
            return gx, gy, math.atan2(py - gy, px - gx)
        return cx, cy, math.atan2(cy - robot[1], cx - robot[0])
