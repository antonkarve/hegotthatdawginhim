"""
Stuck-turn detection and the escape step (owner, 2026-11-25).

On 25 Nov (run2) the robot, boxed in beside a wall, kept trying to turn on
the spot: a 130 deg turn swept its rear into the wall, then 30 s of short
turn attempts, each stopped by Nav2's collision check. Instead, once turning
makes no progress, the robot steps forward or sideways into free space and
then hands back to whatever was commanding it.

Two triggers, on the command actually sent to the robot and the IMU yaw:
- blocked turn: over a window, the turn commanded on the spot is large and
  the heading change in the commanded direction is a small share of it;
- repeated turns: several separate turns on the spot within a window, with
  no translation commanded in it.

The escape direction comes from obstacle points in the footprint frame (the
lidar scan, and the keepout mask's cells, which the lidar does not see):
the free travel of the body rectangle (plus a margin) forward, left, right
and, last, back (run2: a keepout closed over the robot's front left only
the way back).
ROS-free; times are seconds on any monotonic clock.
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, List, Optional, Sequence, Tuple

Point = Tuple[float, float]
Velocity = Tuple[float, float, float]

FORWARD = 'forward'
LEFT = 'left'
RIGHT = 'right'
BACK = 'back'
DIRECTIONS = {FORWARD: (1.0, 0.0), LEFT: (0.0, 1.0), RIGHT: (0.0, -1.0),
              BACK: (-1.0, 0.0)}
BLOCKED = 'blocked turn'
REPEATED = 'repeated turns'
NO_PROGRESS = 'no progress'


@dataclass(frozen=True)
class UnstickParams:
    """Thresholds; every value comes from the node's parameters."""

    turn_min_rps: float          # |wz| above this, with no translation: a turn on the spot
    translate_max_mps: float     # |vx|, |vy| at or below this: no translation
    blocked_window_s: float      # blocked turn: judged over this window
    blocked_min_turn_rad: float  # at least this much turn commanded in it
    blocked_max_ratio: float     # heading change below this share of it
    repeat_window_s: float       # repeated turns: within this window
    repeat_turns: int            # at least this many separate turns
    turn_gap_s: float            # a pause this long ends a turn
    body_length_m: float
    body_width_m: float
    margin_m: float              # added to the body on every side
    escape_distance_m: float     # step this far
    escape_min_m: float          # shorter steps than this are not worth it
    escape_speed_mps: float
    escape_timeout_s: float
    stop_clearance_m: float      # stop the step when free travel falls below this


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class TurnStallDetector:
    """Watches commands and heading; says when turning makes no progress."""

    def __init__(self, params: UnstickParams) -> None:
        self._p = params
        # (t, dt, commanded wz on the spot or 0, heading change, translating)
        self._samples: Deque[Tuple[float, float, float, float, bool]] = \
            deque()
        self._turn_starts: Deque[float] = deque()
        self._last: Optional[Tuple[float, float]] = None   # (t, yaw)
        self._turning = False
        self._last_turn_t = -math.inf

    def reset(self) -> None:
        """Forget everything (after an escape, or out of navigation)."""
        self._samples.clear()
        self._turn_starts.clear()
        self._last = None
        self._turning = False
        self._last_turn_t = -math.inf

    def update(self, t: float, cmd: Velocity, yaw: float) -> Optional[str]:
        """Add one output tick; return BLOCKED, REPEATED or None."""
        p = self._p
        vx, vy, wz = cmd
        translating = max(abs(vx), abs(vy)) > p.translate_max_mps
        on_spot = abs(wz) > p.turn_min_rps and not translating
        if self._last is None:
            self._last = (t, yaw)
            return None
        dt = t - self._last[0]
        dyaw = _wrap(yaw - self._last[1])
        self._last = (t, yaw)
        if dt <= 0.0 or dt > 1.0:
            return None
        self._samples.append((t, dt, wz if on_spot else 0.0, dyaw,
                              translating))
        if on_spot:
            if not self._turning or t - self._last_turn_t > p.turn_gap_s:
                self._turn_starts.append(t)
            self._turning = True
            self._last_turn_t = t
        elif t - self._last_turn_t > p.turn_gap_s:
            self._turning = False
        horizon = max(p.blocked_window_s, p.repeat_window_s)
        while self._samples and self._samples[0][0] < t - horizon:
            self._samples.popleft()
        while self._turn_starts and \
                self._turn_starts[0] < t - p.repeat_window_s:
            self._turn_starts.popleft()
        if self._blocked(t):
            return BLOCKED
        if self._repeated(t):
            return REPEATED
        return None

    def _blocked(self, t: float) -> bool:
        p = self._p
        commanded = achieved = 0.0
        for ts, dt, wz, dyaw, _ in self._samples:
            if ts < t - p.blocked_window_s or wz == 0.0:
                continue
            commanded += abs(wz) * dt
            achieved += max(0.0, math.copysign(1.0, wz) * dyaw)
        return commanded >= p.blocked_min_turn_rad and \
            achieved < p.blocked_max_ratio * commanded

    def _repeated(self, t: float) -> bool:
        p = self._p
        if len(self._turn_starts) < p.repeat_turns:
            return False
        first = self._turn_starts[0]
        return not any(tr for ts, _, _, _, tr in self._samples if ts >= first)


class ProgressWatch:
    """
    Says when the robot has neither moved nor turned for a while.

    Simulation of 25 Nov (competition arena, 0.3 m/s): Nav2 refused to move
    from where the robot stood ("collision ahead", then "controller
    patience exceeded", repeated) and commanded no turn at all, so the turn
    triggers never fired. Fed only while Nav2 drives; reset otherwise.
    """

    def __init__(self, stall_s: float, move_m: float, turn_rad: float) -> None:
        self._stall_s = stall_s
        self._move_m = move_m
        self._turn_rad = turn_rad
        self._anchor: Optional[Tuple[float, float, float, float]] = None

    def reset(self) -> None:
        """Start again from the next sample."""
        self._anchor = None

    def update(self, t: float, xy: Point, yaw: float) -> bool:
        """Add a pose; True when stalled for stall_s."""
        if self._anchor is None:
            self._anchor = (t, xy[0], xy[1], yaw)
            return False
        t0, x0, y0, yaw0 = self._anchor
        if math.hypot(xy[0] - x0, xy[1] - y0) > self._move_m or \
                abs(_wrap(yaw - yaw0)) > self._turn_rad:
            self._anchor = (t, xy[0], xy[1], yaw)
            return False
        return t - t0 >= self._stall_s


def free_travel(points: Sequence[Point], direction: str,
                params: UnstickParams, cap_m: float) -> float:
    """
    Free travel of the inflated body rectangle along direction.

    points are obstacle points in the footprint frame (x forward, y left,
    origin at the body centre). A point beside the body's path stops it at
    the point; points behind the motion are ignored. Capped at cap_m.
    """
    ux, uy = DIRECTIONS[direction]
    half_along = (params.body_length_m if ux else params.body_width_m) / 2.0 \
        + params.margin_m
    half_across = (params.body_width_m if ux else params.body_length_m) / 2.0 \
        + params.margin_m
    best = cap_m
    for x, y in points:
        along = x * ux + y * uy
        across = -x * uy + y * ux
        if along <= 0.0 or abs(across) > half_across:
            continue
        best = min(best, max(0.0, along - half_along))
    return best


def choose_escape(points: Sequence[Point], params: UnstickParams
                  ) -> Optional[Tuple[str, float, List[Tuple[str, float]]]]:
    """
    Pick the escape step: (direction, distance, free travel of each).

    Forward when it has room for the full step; otherwise the side with the
    most room for it; otherwise back, if it has room for it; otherwise the
    direction with the most room, if at least escape_min_m. None when
    nothing has that much room.
    """
    p = params
    cap = p.escape_distance_m + p.margin_m
    room = [(d, free_travel(points, d, p, cap))
            for d in (FORWARD, LEFT, RIGHT, BACK)]
    full = {d: r for d, r in room if r >= p.escape_distance_m}
    if FORWARD in full:
        return FORWARD, p.escape_distance_m, room
    sides = [(d, full[d]) for d in (LEFT, RIGHT) if d in full]
    if sides:
        return max(sides, key=lambda dr: dr[1])[0], p.escape_distance_m, room
    if BACK in full:
        return BACK, p.escape_distance_m, room
    d, r = max(room, key=lambda dr: dr[1])
    if r >= p.escape_min_m:
        return d, r, room
    return None


class EscapeMove:
    """A straight step in the footprint frame, measured on the odometry."""

    def __init__(self, direction: str, distance_m: float, start_t: float,
                 start_xy: Optional[Point], params: UnstickParams) -> None:
        self.direction = direction
        self.distance_m = distance_m
        self._p = params
        self._start_t = start_t
        self._start_xy = start_xy
        self.result: Optional[str] = None   # 'done', 'timeout', 'blocked'

    def step(self, t: float, xy: Optional[Point],
             points: Optional[Sequence[Point]]) -> Velocity:
        """Velocity for this tick; zero once finished (see result)."""
        if self.result is not None:
            return (0.0, 0.0, 0.0)
        p = self._p
        if self._start_xy is None and xy is not None:
            self._start_xy = xy
        if self._start_xy is not None and xy is not None:
            moved = math.hypot(xy[0] - self._start_xy[0],
                               xy[1] - self._start_xy[1])
        else:
            moved = p.escape_speed_mps * (t - self._start_t)
        if moved >= self.distance_m - 1e-3:
            self.result = 'done'
        elif t - self._start_t > p.escape_timeout_s:
            self.result = 'timeout'
        elif points is not None and free_travel(
                points, self.direction, p, p.stop_clearance_m + 1.0) \
                < p.stop_clearance_m:
            self.result = 'blocked'
        if self.result is not None:
            return (0.0, 0.0, 0.0)
        ux, uy = DIRECTIONS[self.direction]
        return (ux * p.escape_speed_mps, uy * p.escape_speed_mps, 0.0)
