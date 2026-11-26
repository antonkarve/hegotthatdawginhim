"""
Covered lidar: detection from the scan and the turns that shake it off.

PLAN_P5_MISSION_NAV.md, decisions P5-D9 and P5-D10. ROS-free.

Passing through the curtain, it may drape over the lidar (owner,
2026-11-24). Whatever lies on the lidar is nearer than the slice's minimum
range, so the scan goes empty: the share of beams ahead that have a return
falls from over 50 % (lowest seen in the three runs of 2026-11-24: 22 %,
one sample; typically 84 to 88 %) to about none. What a covered lidar
really returns is UNVERIFIED (no recording).

A wall is not a cover (run9, 2026-11-26): the robot walked up to a wall,
the wall came inside the slice's minimum range and the beams ahead went
empty, while the beams to the sides still had returns. So the lidar counts
as covered only if the whole scan is nearly empty as well (all_share).
AheadTracker gives the free distance ahead for the terrain crossing's wall
check, and remembers a wall that has come inside the minimum range.
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence

PAUSE, SHAKE, RESUME, DONE, ABORTED = (
    'pause', 'shake', 'resume', 'done', 'aborted')
REQ_PAUSE_SLAM, REQ_RESUME_SLAM = 'pause_slam', 'resume_slam'
STILL_COVERED = 'lidar still covered'


def front_share(ranges: Sequence[float], angle_min: float,
                angle_increment: float, half_angle_rad: float,
                range_min: float, range_max: float) -> Optional[float]:
    """
    Return the share of beams near straight ahead that have a return.

    Beams within half_angle_rad of the scan's x axis; a return is a finite
    range inside [range_min, range_max]. None if no beam lies in the sector.
    """
    total = hits = 0
    for i, r in enumerate(ranges):
        a = angle_min + i * angle_increment
        if abs(math.atan2(math.sin(a), math.cos(a))) > half_angle_rad:
            continue
        total += 1
        if math.isfinite(r) and range_min <= r <= range_max:
            hits += 1
    return None if total == 0 else hits / total


def scan_share(ranges: Sequence[float], range_min: float,
               range_max: float) -> Optional[float]:
    """Return the share of all beams that have a return; None if no beam."""
    if not len(ranges):
        return None
    hits = sum(1 for r in ranges
               if math.isfinite(r) and range_min <= r <= range_max)
    return hits / len(ranges)


def nearest_ahead(ranges: Sequence[float], angle_min: float,
                  angle_increment: float, half_width_m: float,
                  range_min: float, range_max: float) -> Optional[float]:
    """
    Return how far ahead the nearest return in the robot's lane is, or None.

    The lane is the strip half_width_m either side of the scan's x axis,
    ahead of the robot: a sector would catch the side walls of a corridor
    (curtain simulation, 2026-11-26). The distance is along the x axis.
    """
    best = None
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min <= r <= range_max):
            continue
        a = angle_min + i * angle_increment
        ahead, side = r * math.cos(a), r * math.sin(a)
        if ahead > 0.0 and abs(side) <= half_width_m and \
                (best is None or ahead < best):
            best = ahead
    return best


@dataclass
class AheadTracker:
    """
    Free distance ahead, remembering a wall inside the minimum range.

    A return nearer than the slice's range_min is dropped, so a wall that
    has come that near shows as no return at all. If the last return seen
    ahead was within near_m, an empty sector means the wall is still there:
    range_min is given (an upper bound) until a return is seen again, or
    until the robot has moved further than that last return from where it
    was seen (it went through: a curtain, not a wall).
    """

    range_min: float
    near_m: float                   # a last return this near: wall inside
    _last: Optional[float] = None
    _at: Optional[tuple] = None     # where the robot was at that return

    def update(self, nearest: Optional[float],
               pose: Optional[tuple] = None) -> Optional[float]:
        """
        Take one scan's nearest return ahead; return the free distance.

        pose: the robot's (x, y), if known, to tell a curtain passed
        through from a wall still ahead.
        """
        if nearest is not None:
            self._last, self._at = nearest, pose
            return nearest
        if self._last is not None and self._last <= self.near_m:
            if pose is None or self._at is None or math.hypot(
                    pose[0] - self._at[0], pose[1] - self._at[1]) <= \
                    self._last:
                return self.range_min
        self._last = self._at = None
        return None


@dataclass
class CoverDetector:
    """Covered after a low share has lasted hold_s; clear likewise."""

    cover_share: float              # below this the lidar may be covered
    clear_share: float              # above this it sees again
    hold_s: float
    cover_all_share: float = 1.0    # and the whole scan below this (1: off)
    covered: bool = False
    _since: Optional[float] = None

    def update(self, t: float, share: Optional[float],
               all_share: Optional[float] = None) -> bool:
        """Take one scan's shares at time t; return whether covered."""
        if share is None:
            self._since = None
            return self.covered
        if not self.covered:
            changing = share < self.cover_share and (
                all_share is None or all_share < self.cover_all_share)
        else:
            changing = share > self.clear_share
        if not changing:
            self._since = None
        elif self._since is None:
            self._since = t
        elif t - self._since >= self.hold_s:
            self.covered = not self.covered
            self._since = None
        return self.covered


@dataclass(frozen=True)
class ShakeParams:
    """Parameters of the turns (all from config)."""

    arc_rad: float                  # either side of the starting heading
    turn_rps: float                 # steady rate: the turns are meant to shake
    turn_tol_rad: float             # an arc ends this near its end
    timeout_s: float
    request_timeout_s: float


@dataclass
class ShakeOutput:
    """What the node must do this tick."""

    wz: float = 0.0
    requests: List[str] = field(default_factory=list)
    stage: str = PAUSE
    finished: bool = False
    success: bool = False
    error: str = ''


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class ShakeOff:
    """
    Pause SLAM, turn in alternating arcs until the lidar is clear, resume.

    Arcs, not full turns: the robot can make a full turn only within a few
    centimetres of a cell centre. On a timeout SLAM stays paused, so that
    nothing is mapped from a covered lidar; the error is STILL_COVERED.
    """

    def __init__(self, p: ShakeParams, yaw: float, t0: float) -> None:
        """Start at heading yaw at time t0."""
        self.p = p
        self.stage = PAUSE
        self.error = ''
        self._yaw0 = yaw
        self._side = 1.0
        self._t0 = t0
        self._sent: dict = {}
        self._done: set = set()

    def _finish(self, stage: str, error: str = '') -> ShakeOutput:
        self.stage, self.error = stage, error
        return ShakeOutput(stage=stage, finished=True,
                           success=stage == DONE, error=error)

    def _ask(self, out: ShakeOutput, name: str, t: float) -> None:
        if name not in self._sent:
            self._sent[name] = t
            out.requests.append(name)

    def step(self, t: float, yaw: float, covered: bool,
             replies: Optional[dict] = None) -> ShakeOutput:
        """Advance one control tick."""
        if self.stage in (DONE, ABORTED):
            return ShakeOutput(stage=self.stage, finished=True,
                               success=self.stage == DONE, error=self.error)
        for name, (ok, err) in (replies or {}).items():
            if name in self._sent and name not in self._done:
                if not ok:
                    return self._finish(ABORTED, f'{name} refused: {err}')
                self._done.add(name)
        for name, sent in self._sent.items():
            if name not in self._done and \
                    t - sent > self.p.request_timeout_s:
                return self._finish(ABORTED, f'{name}: no reply')
        out = ShakeOutput(stage=self.stage)
        if self.stage == PAUSE:
            self._ask(out, REQ_PAUSE_SLAM, t)
            if REQ_PAUSE_SLAM in self._done:
                self.stage = SHAKE
        elif self.stage == SHAKE:
            if not covered:
                self.stage = RESUME
            elif t - self._t0 > self.p.timeout_s:
                return self._finish(ABORTED, STILL_COVERED)
            else:
                err = _wrap(self._yaw0 + self._side * self.p.arc_rad - yaw)
                if abs(err) < self.p.turn_tol_rad:
                    self._side = -self._side
                    err = _wrap(self._yaw0 + self._side * self.p.arc_rad
                                - yaw)
                out.wz = math.copysign(self.p.turn_rps, err)
        if self.stage == RESUME:
            self._ask(out, REQ_RESUME_SLAM, t)
            if REQ_RESUME_SLAM in self._done:
                return self._finish(DONE)
        out.stage = self.stage
        return out
