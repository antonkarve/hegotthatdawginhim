"""
Scripted crossing along straight legs: terrain cells and curtains. ROS-free.

PLAN_P5_MISSION_NAV.md, decisions P5-D3, P5-D6 and P5-D8.

A crossing is a route of points in the map frame, walked leg by leg in a
straight line. A terrain cell crossed straight is one leg from the centre
of the cell before to the centre of the cell after; with a turn inside it
is two legs that meet at the terrain cell's centre; a curtain is one leg
from one cell centre to the next. The node calls step() every control
period with the robot's pose and the replies to earlier requests, and
carries out what comes back: a body velocity and gait requests. Stages:

  TURN     turn on the spot to the leg's direction, then sidestep onto
           the leg's line (Nav2 delivers the robot with up to 0.15 m of
           sideways error)
  SWITCH   first leg only, if a gait is asked for: stand still
           stop_hold_s, request the crossing gait, wait for the reply and
           gait_settle_s (gaits change only from a stop, spec C4)
  GO       walk the leg at speed_mps with the heading held; no sideways
           command, and the turn rate capped at go_max_turn_rps (heading
           corrections only; turns happen in TURN). A following leg
           in the same direction is walked without stopping
  BACKOFF  no progress for stall_s (a wall taken for a curtain): walk
           back backoff_m, then ABORTED with the error STALLED
  RETURN   stand still stop_hold_s, request the normal gait, wait (left
           out with return_gait false: a curtain push ends inside the
           terrain cell assumed behind the curtain, still in the terrain
           gait)
  DONE     success
  ABORTED  stopped; error says why

The pose comes from SLAM, which keeps running; no ToF is used for now
(P5-D6). The inputs leave room for one: a later check needs only another
field in Inputs and a condition in GO.

Wall check (run9, 2026-11-26: a crossing of a cell wrongly reported as
terrain walked the robot into a wall): with wall_front_m set, GO aborts
with WALL_AHEAD when the free distance ahead from the scan (Inputs.ahead_m)
is less than what is left to walk straight on plus wall_front_m (the
robot's length ahead of its centre), for wall_hold_s. Not checked while
pitched more than wall_max_pitch_rad (on a tile the slice is tilted).

Owner, 2026-11-26 (run11: the tile lay one cell beyond the cell reported,
the crossing ended on top of it and the normal gait was asked for there):

- gait_first: the crossing gait is asked for where the robot stands,
  before the turn and the sidestep onto the line (the terrain gait does not
  need a careful line-up; SWITCH comes before TURN).
- With tilt_on_rad set, the crossing counts tilt episodes (|pitch| over
  tilt_on_rad, then under tilt_off_rad): climbing onto a tile is one,
  coming down is another. At the end of the route, a robot that is tilted,
  or has climbed and not come down, walks straight on until it is down and
  has gone level_m further, at most extend_max_m beyond the end. If it is
  still up then, the crossing ends without the normal gait (in doubt: the
  terrain gait stays on; Output.kept_gait).
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

TURN, SWITCH, GO, BACKOFF, RETURN, DONE, ABORTED = (
    'turn', 'switch', 'go', 'backoff', 'return', 'done', 'aborted')
REQ_CROSSING_GAIT, REQ_NORMAL_GAIT = 'crossing_gait', 'normal_gait'
NOT_STOPPED = 'not_stopped'           # the manager's refusal while moving (C4)
STALLED = 'no progress'
WALL_AHEAD = 'wall ahead'

Point = Tuple[float, float]


@dataclass(frozen=True)
class StraightParams:
    """Behaviour parameters (all from config)."""

    speed_mps: float                   # along a leg
    heading_gain: float                # rad/s per rad of heading error
    max_turn_rps: float                # while turning on the spot
    go_max_turn_rps: float             # heading corrections while walking
    turn_tol_rad: float                # TURN ends within this of the leg
    align_tol_m: float                 # and within this of its line
    align_gain: float                  # m/s sideways per metre off the line
    align_speed_mps: float
    arrive_tol_m: float                # a leg ends this far before its end
    turn_timeout_s: float
    timeout_s: float                   # the whole crossing
    max_heading_error_rad: float       # while walking a leg
    max_pitch_rad: float
    stall_s: float                     # no progress for this long
    stall_progress_m: float            # less than this counts as none
    backoff_m: float                   # walked back after a stall; 0: none
    backoff_speed_mps: float
    stop_hold_s: float                 # stand still before a gait request
    gait_settle_s: float               # wait after a gait reply
    request_timeout_s: float
    use_gait: bool                     # request the crossing gait
    return_gait: bool = True           # and the normal gait at the end; False
    #                                    leaves the robot in the crossing gait
    #                                    (it has stopped inside a terrain cell)
    gait_retries: int = 0              # a gait request refused as not_stopped
    gait_retry_s: float = 1.0          # is sent again this long later, up to
    #                                    gait_retries times (run4, 25 Nov: the
    #                                    robot was still settling after a
    #                                    crossing in the high-step gait)
    pitch_hold_s: float = 0.0          # pitch over max_pitch_rad this long
    #                                    without a break aborts (IMU spikes)
    wall_front_m: float = 0.0          # free distance needed beyond the way
    #                                    left: the body ahead of its centre
    #                                    plus a margin; 0: no wall check
    wall_hold_s: float = 0.0           # too little room for this long aborts
    wall_max_pitch_rad: float = 0.0    # no wall check when pitched more
    gait_first: bool = False           # crossing gait before turn and line-up
    tilt_on_rad: float = 0.0           # |pitch| over this: tilted; 0: the
    #                                    route's end is the end (no extension)
    tilt_off_rad: float = 0.0          # under this: level again
    extend_max_m: float = 0.0          # walked on at most this far past the end
    level_m: float = 0.0               # and this far after coming down


@dataclass
class Inputs:
    """One control tick's view of the robot."""

    t: float
    x: float                           # map
    y: float
    yaw: float
    pitch: float = 0.0
    replies: dict = field(default_factory=dict)   # request -> (ok, error)
    ahead_m: Optional[float] = None    # free distance ahead from the scan


@dataclass
class Output:
    """What the node must do this tick."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    requests: List[str] = field(default_factory=list)
    stage: str = TURN
    finished: bool = False
    success: bool = False
    error: str = ''
    progress_m: float = 0.0            # walked along the legs so far
    kept_gait: bool = False            # ended without the normal gait (in doubt)
    extended_m: float = 0.0            # walked past the end of the route


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clip(v: float, limit: float) -> float:
    return max(-limit, min(limit, v))


class StraightCrossing:
    """One crossing along a route of at least two points."""

    def __init__(self, p: StraightParams, route: Sequence[Point],
                 t0: float) -> None:
        """Start turning to the first leg at time t0."""
        if len(route) < 2:
            raise ValueError('a route needs at least two points')
        self.p = p
        self.route = [(float(x), float(y)) for x, y in route]
        for a, b in zip(self.route, self.route[1:]):
            if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-3:
                raise ValueError('a leg has no length')
        self.stage = TURN
        self.error = ''
        self.engaged = False            # the crossing gait was requested
        self._leg = 0
        self._t0 = t0
        self._stage_t = t0
        self._done_m = 0.0              # length of the legs walked
        self._progress_m = 0.0
        self._pitch_over_t: Optional[float] = None
        self._wall_t: Optional[float] = None
        self._tilted = False            # in a tilt episode now
        self._episodes = 0              # tilt episodes completed
        self._down_at: Optional[float] = None   # along, when it came down
        self.kept_gait = False
        self.extended_m = 0.0
        if p.gait_first and p.use_gait:
            self.stage = SWITCH
        self._best = -math.inf          # stall check on the current leg
        self._best_t = t0
        self._back_from: Optional[float] = None
        self._returning = False
        self._gait_tries: dict = {}
        self._pending: dict = {}
        self._done_req: set = set()
        self._reply_t: Optional[float] = None

    # Geometry of the current leg

    def _leg_frame(self, x: float, y: float) -> Tuple[float, float, float,
                                                      float]:
        """Return (heading, length, along, left of the line) for a pose."""
        (ax, ay), (bx, by) = self.route[self._leg], self.route[self._leg + 1]
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length
        dx, dy = x - ax, y - ay
        return (math.atan2(uy, ux), length, dx * ux + dy * uy,
                -dx * uy + dy * ux)

    def _same_direction_next(self) -> bool:
        if self._leg + 2 >= len(self.route):
            return False
        h0 = self._leg_frame(*self.route[self._leg])[0]
        (ax, ay), (bx, by) = self.route[self._leg + 1], \
            self.route[self._leg + 2]
        return abs(_wrap(math.atan2(by - ay, bx - ax) - h0)) < \
            self.p.turn_tol_rad

    def _straight_rest(self, along: float, length: float) -> float:
        """Return what is left to walk without a turn, from the pose."""
        rest = max(0.0, length - along)
        h0 = self._leg_frame(*self.route[self._leg])[0]
        for (ax, ay), (bx, by) in zip(self.route[self._leg + 1:],
                                      self.route[self._leg + 2:]):
            if abs(_wrap(math.atan2(by - ay, bx - ax) - h0)) >= \
                    self.p.turn_tol_rad:
                break
            rest += math.hypot(bx - ax, by - ay)
        return rest

    def _wall(self, inp: Inputs, along: float, length: float) -> bool:
        """Return whether the way left has been blocked for wall_hold_s."""
        p = self.p
        if p.wall_front_m <= 0.0 or inp.ahead_m is None or \
                abs(inp.pitch) > p.wall_max_pitch_rad or \
                inp.ahead_m >= self._straight_rest(along, length) + \
                p.wall_front_m:
            self._wall_t = None
            return False
        if self._wall_t is None:
            self._wall_t = inp.t
        return inp.t - self._wall_t >= p.wall_hold_s - 1e-6

    def _note_tilt(self, pitch: float) -> None:
        """Count tilt episodes: up onto a tile is one, down another."""
        p = self.p
        if p.tilt_on_rad <= 0.0:
            return
        if not self._tilted and abs(pitch) > p.tilt_on_rad:
            self._tilted = True
        elif self._tilted and abs(pitch) < p.tilt_off_rad:
            self._tilted = False
            self._episodes += 1

    def _up(self) -> bool:
        """Return whether the robot is tilted, or has climbed and is not down."""
        return self._tilted or self._episodes % 2 == 1

    def _end(self, t: float, kept_gait: bool) -> Output:
        """End the last leg: the normal gait, or none when in doubt."""
        p = self.p
        self.kept_gait = kept_gait and p.use_gait
        if p.use_gait and p.return_gait and not kept_gait:
            self._go(RETURN, t)
            self._returning = False
            return Output(stage=RETURN, progress_m=self._progress_m,
                          extended_m=self.extended_m)
        self._go(DONE, t)
        return Output(stage=DONE, finished=True, success=True,
                      progress_m=self._progress_m, kept_gait=self.kept_gait,
                      extended_m=self.extended_m)

    # Requests

    def _go(self, stage: str, t: float) -> None:
        self.stage = stage
        self._stage_t = t

    def _abort(self, why: str, t: float) -> Output:
        self.error = why
        self._go(ABORTED, t)
        return Output(stage=ABORTED, finished=True, error=why,
                      progress_m=self._progress_m)

    def _replies(self, inp: Inputs) -> str:
        for name, (ok, err) in inp.replies.items():
            if name in self._pending:
                del self._pending[name]
                if not ok and err == NOT_STOPPED and \
                        self._gait_tries.get(name, 0) < self.p.gait_retries:
                    self._retry(name, inp.t)
                    continue
                if not ok:
                    return f'{name} refused: {err}'
                self._done_req.add(name)
                self._reply_t = inp.t
        for name, sent in self._pending.items():
            if inp.t - sent > self.p.request_timeout_s:
                return f'{name}: no reply'
        return ''

    def _retry(self, name: str, t: float) -> None:
        """Send a gait request again gait_retry_s from now."""
        self._gait_tries[name] = self._gait_tries.get(name, 0) + 1
        self._stage_t = t - self.p.stop_hold_s + self.p.gait_retry_s
        if name == REQ_NORMAL_GAIT:
            self._returning = False
        elif name == REQ_CROSSING_GAIT:
            self.engaged = False

    def _request_after_hold(self, out: Output, name: str, t: float) -> bool:
        """Send a gait request once the robot has stood still; True if sent."""
        if t - self._stage_t < self.p.stop_hold_s:
            return False
        self._pending[name] = t
        out.requests.append(name)
        self._reply_t = None
        return True

    def _settled(self, name: str, t: float) -> bool:
        return name in self._done_req and self._reply_t is not None and \
            t - self._reply_t >= self.p.gait_settle_s

    def _start_leg(self, t: float) -> None:
        self._best, self._best_t = -math.inf, t
        self._go(GO, t)

    # Control

    def step(self, inp: Inputs) -> Output:
        """Advance one control tick."""
        p, t = self.p, inp.t
        if self.stage in (DONE, ABORTED):
            return Output(stage=self.stage, finished=True,
                          success=self.stage == DONE, error=self.error,
                          progress_m=self._progress_m,
                          kept_gait=self.kept_gait,
                          extended_m=self.extended_m)
        err = self._replies(inp)
        if err:
            return self._abort(err, t)
        if t - self._t0 > p.timeout_s and self.stage != BACKOFF:
            return self._abort('timeout', t)
        out = Output(stage=self.stage, progress_m=self._progress_m)
        heading, length, along, left = self._leg_frame(inp.x, inp.y)
        herr = _wrap(heading - inp.yaw)

        if self.stage == TURN:
            turned = abs(herr) < p.turn_tol_rad
            if turned and abs(left) < p.align_tol_m:
                if self._leg == 0 and p.use_gait and not self.engaged:
                    self._go(SWITCH, t)
                else:
                    self._start_leg(t)
                out.stage = self.stage
                return out
            if t - self._stage_t > p.turn_timeout_s:
                return self._abort('could not turn onto the line', t)
            out.wz = _clip(p.heading_gain * herr, p.max_turn_rps)
            if turned:
                # Left of the line is corrected by moving right.
                out.vy = _clip(-p.align_gain * left, p.align_speed_mps)
            return out

        if self.stage == SWITCH:
            if not self.engaged:
                self.engaged = self._request_after_hold(
                    out, REQ_CROSSING_GAIT, t)
            elif self._settled(REQ_CROSSING_GAIT, t):
                if p.gait_first:
                    self._go(TURN, t)       # line up in the crossing gait
                else:
                    self._start_leg(t)
                out.stage = self.stage
            return out

        if self.stage == GO:
            if abs(herr) > p.max_heading_error_rad:
                return self._abort('heading error', t)
            if abs(inp.pitch) > p.max_pitch_rad:
                if self._pitch_over_t is None:
                    self._pitch_over_t = t
                if t - self._pitch_over_t >= p.pitch_hold_s - 1e-6:
                    return self._abort('pitch', t)
            else:
                self._pitch_over_t = None
            was_up = self._up()
            self._note_tilt(inp.pitch)
            if was_up and not self._up():
                self._down_at = self._done_m + along    # came down here
            self._progress_m = self._done_m + max(0.0, min(along, length))
            out.progress_m = self._progress_m
            last = self._leg + 2 >= len(self.route)
            past = along - (length - p.arrive_tol_m)    # beyond the leg's end
            if past < 0.0 and self._wall(inp, along, length):
                return self._abort(WALL_AHEAD, t)
            if past >= 0.0 and not last:
                self._done_m += length
                straight_on = self._same_direction_next()
                self._leg += 1
                if straight_on:
                    self._start_leg(t)
                    out.vx = p.speed_mps
                else:
                    self._go(TURN, t)
                out.stage = self.stage
                return out
            if past >= 0.0:
                # The end of the route. Up on a tile (or tilted): walk on
                # until down and level_m further, at most extend_max_m.
                self.extended_m = max(0.0, past)
                if p.tilt_on_rad <= 0.0 or (
                        not self._up() and self._episodes == 0):
                    return self._end(t, kept_gait=False)    # never tilted
                walked = self._done_m + along
                if not self._up() and self._down_at is not None and \
                        walked - self._down_at >= p.level_m:
                    return self._end(t, kept_gait=False)    # down and clear
                if past >= p.extend_max_m or self._wall(inp, along, along):
                    return self._end(t, kept_gait=self._up())
            if along > self._best + p.stall_progress_m:
                self._best, self._best_t = along, t
            elif t - self._best_t > p.stall_s:
                if p.backoff_m > 0.0:
                    self._back_from = along
                    self._go(BACKOFF, t)
                    out.stage = BACKOFF
                    return out
                return self._abort(STALLED, t)
            out.vx = p.speed_mps
            out.wz = _clip(p.heading_gain * herr, p.go_max_turn_rps)
            return out

        if self.stage == BACKOFF:
            gone = self._back_from - along
            limit = 2.0 * p.backoff_m / max(p.backoff_speed_mps, 1e-6)
            if gone >= p.backoff_m or t - self._stage_t > limit:
                return self._abort(STALLED, t)
            out.vx = -p.backoff_speed_mps
            return out

        if self.stage == RETURN:
            if not self._returning:
                self._returning = self._request_after_hold(
                    out, REQ_NORMAL_GAIT, t)
            elif self._settled(REQ_NORMAL_GAIT, t):
                self._go(DONE, t)
                return Output(stage=DONE, finished=True, success=True,
                              progress_m=self._progress_m,
                              extended_m=self.extended_m)
        return out
