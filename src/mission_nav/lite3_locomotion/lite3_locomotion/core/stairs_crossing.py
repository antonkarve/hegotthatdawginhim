"""
Stairs crossing state machine. ROS-free.

SPEC_MISSION_NAV.md 2.7 steps 2-6; PLAN_P4_MISSION_NAV.md task 7.

The node calls step() every control period with the latest sensor values
and the replies to earlier requests, and carries out what comes back: a
body velocity for /cmd_vel/behaviour and requests (stairs gait, normal gait,
SLAM pause and resume). Stages:

  TURN     turn to the crossing direction, if one is given (heading_error),
           then sidestep onto the line through the line-up point along
           that direction (cross_track): Nav2 delivers the robot with up
           to 0.15 m of sideways error, and the cell after the stairs
           leaves about that much room
  LINEUP   turn until the left and right ToF columns agree (squared up)
  CONFIRM  back off slowly while the rise is nearer than min_confirm_m
           (the ToF needs floor in view before it); then
           a rise ahead must be seen (stairs.stepped_profile) and, with
           lidar_confirm, it must be shown not to be a wall for
           confirm_ticks ticks in a row: by the lidar slice from 0.50 m
           (stairs.lidar_verdict), by the ToF nearer (stairs.tof_verdict)
  SWITCH   stand still stop_hold_s, request the stairs gait and the SLAM
           pause, wait for both and for the gait sequence to finish
  CLIMB    walk at climb_speed_mps holding the heading at the climb start;
           exit on level floor and small pitch (stairs.ExitDetector)
  CLEAR    walk on exit_clear_m, to about the middle of the cell after
           the stairs and out of Nav2's keepout around them; stops early
           if something rises nearer than exit_front_min_m ahead
  RETURN   stop; after stop_hold_s request the normal gait and the SLAM
           resume; wait for both and for the gait sequence to finish
  DONE     success
  ABORTED  stopped; the AI state is kept (P4-D5); error says why

Without the ToF (tof_enabled false; no sensor for the challenge, history
2026-11-25) the stages are the same with these changes: TURN also moves
along the crossing line to notof_lineup_back_m behind the line-up point
(along_track), so the first riser is at a known distance and a wall on the
cell side is beyond the scan's minimum range; LINEUP squares up on the map heading to
heading_lineup_tol_rad instead of the ToF columns; CONFIRM has no back-off
and needs confirm_ticks ticks in a row with no wall in the lidar slice
nearer than notof_wall_max_m (stairs.lidar_wall_ahead); CLIMB holds the
crossing direction itself (not the heading left by the squaring, which may
be off by its tolerance) and ends on body pitch alone
(stairs.PitchExitDetector: up, then down, then level); CLEAR walks
exit_clear_m with no front check. Nothing looks ahead after the descent, so
CLIMB is aborted when notof_descent_max_m has been commanded since the body
first tilted down without the level exit being seen.

CENTRE (no ToF, rail_centre true) comes between LINEUP and CONFIRM: the
robot sidesteps to the middle between the two sides of the stairs as the
lidar slice shows them (stairs.rail_offset), holding the crossing direction.
The line-up point comes from the cell grid, which the map can be 0.1 m or
more off; the rails are about 0.8 m apart (owner's photos, 2026-11-25) and a
robot that far off the middle leaves the stairs too near a wall to turn. No
two sides in the scan within data_timeout_s, or an offset over
rail_max_offset_m: not rails, the map position stands and CONFIRM follows.
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional

import numpy as np

from lite3_locomotion.core.stairs import (
    abort_reason, ExitDetector, lidar_verdict, lidar_wall_ahead,
    lineup_error, PitchExitDetector, rise_distance, StairsParams, STEP,
    stepped_profile, tof_verdict, WALL)

CENTRE = 'centre'
TURN, LINEUP, CONFIRM, SWITCH, CLIMB, CLEAR, RETURN, DONE, ABORTED = (
    'turn', 'lineup', 'confirm', 'switch', 'climb', 'clear', 'return',
    'done', 'aborted')
REQ_STAIRS_GAIT, REQ_NORMAL_GAIT = 'stairs_gait', 'normal_gait'
REQ_PAUSE_SLAM, REQ_RESUME_SLAM = 'pause_slam', 'resume_slam'


@dataclass(frozen=True)
class CrossingParams:
    """Behaviour parameters (all from config)."""

    stairs: StairsParams
    side: int                          # ToF zones per row
    left_cols: tuple
    right_cols: tuple
    climb_speed_mps: float
    lineup_gain: float                 # rad/s per metre of lineup error
    heading_gain: float                # rad/s per rad of heading error
    max_turn_rps: float
    lineup_timeout_s: float
    lineup_settle_ticks: int           # consecutive squared ticks needed
    confirm_timeout_s: float
    request_timeout_s: float           # gait / SLAM replies
    data_timeout_s: float              # no ToF frame for this long: abort
    turn_tol_rad: float = 0.1          # TURN ends within this of the direction
    align_tol_m: float = 0.03          # and within this of the crossing line
    align_gain: float = 1.0            # m/s sideways per metre off the line
    align_speed_mps: float = 0.08
    min_confirm_m: float = 0.45        # back off while the rise is nearer
    backoff_speed_mps: float = 0.05
    backoff_max_s: float = 4.0         # at most this long (0.2 m)
    exit_clear_m: float = 0.0          # walk on this far after the last step
    exit_front_min_m: float = 0.42     # but stop if a rise is nearer ahead
    stop_hold_s: float = 0.0           # stand still this long before a gait
    #                                    request (gait changes only from a stop)
    gait_settle_s: float = 0.0         # wait after a gait reply: the manager
    #                                    sends the rest of the codes on a timer
    lidar_confirm: bool = False        # tell a step from a wall by the scan
    confirm_ticks: int = 3             # consecutive "step" verdicts needed
    tof_enabled: bool = True           # False: lidar and IMU pitch only
    heading_lineup_tol_rad: float = 0.03   # no ToF: square up to this
    notof_wall_max_m: float = 0.63     # no ToF: slice returns nearer = wall
    notof_lineup_back_m: float = 0.0   # no ToF: stand this far behind the
    #                                    line-up point, so that a wall on the
    #                                    cell side is beyond the scan's
    #                                    minimum range
    notof_descent_max_m: float = 0.0   # no ToF: abort when this far has been
    #                                    commanded since the descent began
    #                                    with no level floor (0: no limit)
    rail_centre: bool = False          # no ToF: centre between the stairs'
    #                                    sides seen in the scan before CONFIRM
    rail_tol_m: float = 0.03           # centred within this
    rail_max_offset_m: float = 0.25    # a larger offset is not believed


@dataclass
class Inputs:
    """One control tick's view of the robot."""

    t: float
    tof_ranges: Optional[List[float]]  # None until the first frame
    tof_points: Optional[np.ndarray]   # levelled points, NaN rows invalid
    tof_age_s: float
    yaw: float
    pitch: float
    replies: dict = field(default_factory=dict)   # request -> (ok, error)
    scan_ahead: Optional[np.ndarray] = None   # corridor returns, forward m
    scan_age_s: float = math.inf
    heading_error: Optional[float] = None     # crossing direction - yaw
    cross_track: Optional[float] = None       # m left of the crossing line
    along_track: Optional[float] = None       # m past the line-up point
    rail_offset: Optional[float] = None       # m left of the middle between
    #                                           the stairs' sides (scan)


@dataclass
class Output:
    """What the node must do this tick."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    requests: List[str] = field(default_factory=list)
    stage: str = LINEUP
    finished: bool = False
    success: bool = False
    error: str = ''


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class CrossingMachine:
    """One stairs crossing from the line-up pose."""

    def __init__(self, p: CrossingParams, t0: float) -> None:
        """Start lining up at time t0."""
        self.p = p
        self.stage = TURN
        self._backoff_s = 0.0
        self._last_t = t0
        self.error = ''
        self._stage_t = t0
        self._squared = 0
        self.engaged = False            # the stairs gait was requested
        self._confirmed = 0
        self._unsure = 'no step ahead'
        self._pending: dict = {}           # request -> time sent
        self._reply_t: Optional[float] = None
        self._returning = False            # normal gait requested
        self._clear_m = 0.0
        self._done_req: set = set()
        self._heading_ref: Optional[float] = None
        self._climb_t = t0
        self._exit = ExitDetector(p.stairs)
        self._pitch_exit: Optional[PitchExitDetector] = None
        self._descent_m = 0.0
        self._pitch_over_t: Optional[float] = None
        self._rails_seen = False
        self._centred = 0
        self.rail_centred: Optional[bool] = None   # None: stage not reached

    def _go(self, stage: str, t: float) -> None:
        self.stage = stage
        self._stage_t = t

    def _abort(self, why: str, t: float) -> Output:
        self.error = why
        self._go(ABORTED, t)
        return Output(stage=ABORTED, finished=True, error=why)

    def _request(self, out: Output, names: List[str], t: float) -> None:
        for n in names:
            self._pending[n] = t
            out.requests.append(n)

    def _engage(self, out: Output, t: float) -> None:
        """Request the stairs gait once the robot has stood still."""
        if t - self._stage_t >= self.p.stop_hold_s:
            self.engaged = True
            self._request(out, [REQ_STAIRS_GAIT, REQ_PAUSE_SLAM], t)

    def _return(self, out: Output, t: float) -> None:
        """Request the normal gait once the robot has stood still."""
        if t - self._stage_t >= self.p.stop_hold_s:
            self._returning = True
            self._request(out, [REQ_NORMAL_GAIT, REQ_RESUME_SLAM], t)

    def _settled(self, t: float) -> bool:
        """Return whether gait_settle_s has passed since the last reply."""
        if self._reply_t is None:
            self._reply_t = t
        return t - self._reply_t >= self.p.gait_settle_s

    def _replies(self, inp: Inputs) -> str:
        """Take replies; return an error if a request failed or timed out."""
        for name, (ok, err) in inp.replies.items():
            if name in self._pending:
                del self._pending[name]
                if not ok:
                    return f'{name} refused: {err}'
                self._done_req.add(name)
                self._reply_t = inp.t
        for name, sent in self._pending.items():
            if inp.t - sent > self.p.request_timeout_s:
                return f'{name}: no reply'
        return ''

    def _lidar(self, inp: Inputs) -> str:
        """
        Step or wall for the rise ahead; notes why it is unsure.

        The lidar slice judges a rise from 0.50 m, the ToF a nearer one.
        """
        st = self.p.stairs
        rise = rise_distance(inp.tof_points, st)
        verdict = tof_verdict(inp.tof_points, rise, st)
        if verdict in (STEP, WALL) and (
                rise is None or rise < st.scan_min_range_m + st.scan_margin_m):
            return verdict
        if inp.scan_ahead is None or inp.scan_age_s > self.p.data_timeout_s:
            self._unsure = 'no scan to confirm the step'
            return ''
        verdict = lidar_verdict(rise, inp.scan_ahead, st)
        if verdict not in (STEP, WALL):
            self._unsure = 'could not tell a step from a wall'
        return verdict

    def _lineup_heading(self, inp: Inputs, out: Output, t: float) -> None:
        """Square up on the map heading (no ToF); sets out.wz."""
        p = self.p
        err = inp.heading_error
        after = CENTRE if p.rail_centre else CONFIRM
        if err is None:
            # No crossing direction given: nothing to square up to.
            self._go(after, t)
            return
        err = _wrap(err)
        if t - self._stage_t > p.lineup_timeout_s:
            self._abort('could not square up', t)
            return
        if abs(err) < p.heading_lineup_tol_rad:
            self._squared += 1
            if self._squared >= p.lineup_settle_ticks:
                self._go(after, t)
        else:
            self._squared = 0
            out.wz = max(-p.max_turn_rps,
                         min(p.max_turn_rps, p.heading_gain * err))

    def _centre(self, inp: Inputs, out: Output, t: float) -> None:
        """Sidestep to the middle between the stairs' sides; sets out."""
        p = self.p
        off = inp.rail_offset if inp.scan_age_s <= p.data_timeout_s else None
        if off is not None and abs(off) > p.rail_max_offset_m:
            off = None
        if off is None and not self._rails_seen:
            # No two sides where rails would be: the map position stands.
            if t - self._stage_t > p.data_timeout_s:
                self.rail_centred = False
                self._go(CONFIRM, t)
            return
        if t - self._stage_t > p.lineup_timeout_s:
            self._abort('could not centre between the rails', t)
            return
        self._rails_seen = True
        if inp.heading_error is not None:
            out.wz = max(-p.max_turn_rps, min(
                p.max_turn_rps, p.heading_gain * _wrap(inp.heading_error)))
        if off is None:
            self._centred = 0
        elif abs(off) < p.rail_tol_m:
            self._centred += 1
            if self._centred >= p.lineup_settle_ticks:
                self.rail_centred = True
                self._go(CONFIRM, t)
        else:
            self._centred = 0
            # Left of the middle (positive) is corrected by moving right.
            out.vy = max(-p.align_speed_mps,
                         min(p.align_speed_mps, -p.align_gain * off))

    def step(self, inp: Inputs) -> Output:
        """Advance one control tick."""
        p, t = self.p, inp.t
        if self.stage in (DONE, ABORTED):
            return Output(stage=self.stage, finished=True,
                          success=self.stage == DONE, error=self.error)
        err = self._replies(inp)
        if err:
            return self._abort(err, t)
        dt, self._last_t = t - self._last_t, t
        if self.stage == TURN:
            err = inp.heading_error
            off = inp.cross_track
            # Without the ToF the robot also moves onto the line-up point
            # along the line, so the first riser is at a known distance.
            # It stands notof_lineup_back_m behind the point: a wall on the
            # cell side would otherwise be at the scan's minimum range.
            along = None if p.tof_enabled or inp.along_track is None \
                else inp.along_track + p.notof_lineup_back_m
            turned = err is None or abs(_wrap(err)) < p.turn_tol_rad
            if turned and (off is None or abs(off) < p.align_tol_m) and (
                    along is None or abs(along) < p.align_tol_m):
                self._go(LINEUP, t)
            elif t - self._stage_t > p.lineup_timeout_s:
                return self._abort('could not turn to the stairs', t)
            else:
                wz = 0.0 if err is None else max(-p.max_turn_rps, min(
                    p.max_turn_rps, p.heading_gain * _wrap(err)))
                # Sidestep only once facing the stairs: left of the line
                # (positive) is corrected by moving right.
                vy = 0.0 if not turned or off is None else max(
                    -p.align_speed_mps,
                    min(p.align_speed_mps, -p.align_gain * off))
                # Past the point (positive) is corrected by moving back.
                vx = 0.0 if not turned or along is None else max(
                    -p.align_speed_mps,
                    min(p.align_speed_mps, -p.align_gain * along))
                return Output(stage=TURN, vx=vx, vy=vy, wz=wz)
        if p.tof_enabled and self.stage in (LINEUP, CONFIRM, CLIMB, CLEAR) and (
                inp.tof_ranges is None or inp.tof_age_s > p.data_timeout_s):
            if t - self._stage_t > p.data_timeout_s:
                return self._abort('no ToF data', t)
            return Output(stage=self.stage)
        out = Output(stage=self.stage)

        if self.stage == LINEUP and not p.tof_enabled:
            self._lineup_heading(inp, out, t)
            if self.stage == ABORTED:
                return Output(stage=ABORTED, finished=True, error=self.error)
        elif self.stage == CENTRE:
            self._centre(inp, out, t)
            if self.stage == ABORTED:
                return Output(stage=ABORTED, finished=True, error=self.error)
        elif self.stage == CONFIRM and not p.tof_enabled:
            if inp.scan_ahead is None or inp.scan_age_s > p.data_timeout_s:
                self._confirmed = 0
                self._unsure = 'no scan to confirm the step'
            elif lidar_wall_ahead(inp.scan_ahead, p.notof_wall_max_m,
                                  p.stairs.scan_wall_min_hits):
                return self._abort('wall ahead, not a step', t)
            else:
                self._confirmed += 1
            if self._confirmed >= p.confirm_ticks:
                self._go(SWITCH, t)
                self._engage(out, t)
            elif t - self._stage_t > p.confirm_timeout_s:
                return self._abort(self._unsure, t)
        elif self.stage == LINEUP:
            e = lineup_error(inp.tof_ranges, p.side, p.left_cols,
                             p.right_cols)
            if t - self._stage_t > p.lineup_timeout_s:
                return self._abort('could not square up', t)
            if e is not None and abs(e) < p.stairs.lineup_tol_m:
                self._squared += 1
                if self._squared >= p.lineup_settle_ticks:
                    self._go(CONFIRM, t)
            else:
                self._squared = 0
                if e is not None:
                    # Left farther: facing left of square, so turn right.
                    out.wz = max(-p.max_turn_rps,
                                 min(p.max_turn_rps, -p.lineup_gain * e))
        elif self.stage == CONFIRM:
            rise = rise_distance(inp.tof_points, p.stairs)
            if rise is not None and rise < p.min_confirm_m and \
                    self._backoff_s < p.backoff_max_s:
                # Too near for the ToF to see floor before the rise.
                self._backoff_s += dt
                self._stage_t = t           # the confirm time starts after
                self._confirmed = 0
                out.vx = -p.backoff_speed_mps
                return out
            seen = stepped_profile(inp.tof_points, p.stairs)
            verdict = STEP if seen else ''
            if seen and p.lidar_confirm:
                verdict = self._lidar(inp)
                if verdict == WALL:
                    return self._abort('wall ahead, not a step', t)
            self._confirmed = self._confirmed + 1 if verdict == STEP else 0
            if not seen:
                self._unsure = 'no step ahead'
            if self._confirmed >= (p.confirm_ticks if p.lidar_confirm else 1):
                self._go(SWITCH, t)
                self._engage(out, t)
            elif t - self._stage_t > p.confirm_timeout_s:
                return self._abort(self._unsure, t)
        elif self.stage == SWITCH:
            if not self.engaged:
                self._engage(out, t)
            elif {REQ_STAIRS_GAIT, REQ_PAUSE_SLAM} <= self._done_req and \
                    self._settled(t):
                self._go(CLIMB, t)
                self._heading_ref = inp.yaw
                if not p.tof_enabled and inp.heading_error is not None:
                    # The yaw that points along the crossing direction: the
                    # squaring leaves up to heading_lineup_tol_rad, which
                    # held over the crossing is several centimetres sideways.
                    self._heading_ref = inp.yaw + _wrap(inp.heading_error)
                self._climb_t = t
                self._pitch_exit = PitchExitDetector(p.stairs, inp.pitch)
                self._descent_m = 0.0
        elif self.stage == CLIMB:
            herr = _wrap(inp.yaw - self._heading_ref)
            # The pitch abort needs the limit exceeded for abort_pitch_hold_s
            # without a break: one nonsense IMU sample must not stop a climb.
            if abs(inp.pitch) > p.stairs.abort_max_pitch_rad:
                if self._pitch_over_t is None:
                    self._pitch_over_t = t
                held = t - self._pitch_over_t >= \
                    p.stairs.abort_pitch_hold_s - 1e-6
            else:
                self._pitch_over_t = None
                held = True
            why = abort_reason(herr, inp.pitch if held else 0.0,
                               t - self._climb_t, p.stairs)
            if why:
                return self._abort(why, t)
            if p.tof_enabled:
                exited = self._exit.update(inp.tof_points, inp.pitch)
            else:
                exited = self._pitch_exit.update(inp.pitch)
                if self._pitch_exit.phase == 'down' and not exited:
                    self._descent_m += p.climb_speed_mps * dt
                    if 0.0 < p.notof_descent_max_m < self._descent_m:
                        return self._abort(
                            'no level floor after the descent', t)
            if exited:
                self._go(CLEAR, t)
                self._clear_m = 0.0
            else:
                out.vx = p.climb_speed_mps
                out.wz = max(-p.max_turn_rps,
                             min(p.max_turn_rps, -p.heading_gain * herr))
        if self.stage == CLEAR:
            front = rise_distance(inp.tof_points, p.stairs) \
                if p.tof_enabled else None
            if self._clear_m >= p.exit_clear_m or (
                    front is not None and front < p.exit_front_min_m):
                self._go(RETURN, t)
                self._returning = False
                self._return(out, t)
            else:
                herr = _wrap(inp.yaw - self._heading_ref)
                self._clear_m += p.climb_speed_mps * dt
                out.vx = p.climb_speed_mps
                out.wz = max(-p.max_turn_rps,
                             min(p.max_turn_rps, -p.heading_gain * herr))
        elif self.stage == RETURN:
            if not self._returning:
                self._return(out, t)
            elif {REQ_NORMAL_GAIT, REQ_RESUME_SLAM} <= self._done_req and \
                    self._settled(t):
                self._go(DONE, t)
                return Output(stage=DONE, finished=True, success=True)
        out.stage = self.stage
        return out
