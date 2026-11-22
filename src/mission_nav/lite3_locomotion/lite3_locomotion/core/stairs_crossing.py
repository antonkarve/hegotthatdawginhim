"""
Stairs crossing state machine. ROS-free.

SPEC_MISSION_NAV.md 2.7 steps 2-6; PLAN_P4_MISSION_NAV.md task 7.

The node calls step() every control period with the latest sensor values
and the replies to earlier requests, and carries out what comes back: a
body velocity for /cmd_vel/behaviour and requests (stairs gait, normal gait,
SLAM pause and resume). Stages:

  LINEUP   turn until the left and right ToF columns agree (squared up)
  CONFIRM  a rise ahead must be seen (stairs.stepped_profile) and, with
           lidar_confirm, the lidar slice must show it is not a wall
           (stairs.lidar_verdict) for confirm_ticks ticks in a row
  SWITCH   request the stairs gait and the SLAM pause; wait for both
  CLIMB    walk at climb_speed_mps holding the heading at the climb start;
           exit on level floor and small pitch (stairs.ExitDetector)
  RETURN   stop; request the normal gait and the SLAM resume; wait
  DONE     success
  ABORTED  stopped; the AI state is kept (P4-D5); error says why
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional

import numpy as np

from lite3_locomotion.core.stairs import (
    abort_reason, ExitDetector, lidar_verdict, lineup_error, rise_distance,
    StairsParams, STEP, stepped_profile, WALL)

LINEUP, CONFIRM, SWITCH, CLIMB, RETURN, DONE, ABORTED = (
    'lineup', 'confirm', 'switch', 'climb', 'return', 'done', 'aborted')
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
    lidar_confirm: bool = False        # tell a step from a wall by the scan
    confirm_ticks: int = 3             # consecutive "step" verdicts needed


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


@dataclass
class Output:
    """What the node must do this tick."""

    vx: float = 0.0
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
        self.stage = LINEUP
        self.error = ''
        self._stage_t = t0
        self._squared = 0
        self._confirmed = 0
        self._unsure = 'no step ahead'
        self._pending: dict = {}           # request -> time sent
        self._done_req: set = set()
        self._heading_ref: Optional[float] = None
        self._climb_t = t0
        self._exit = ExitDetector(p.stairs)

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

    def _replies(self, inp: Inputs) -> str:
        """Take replies; return an error if a request failed or timed out."""
        for name, (ok, err) in inp.replies.items():
            if name in self._pending:
                del self._pending[name]
                if not ok:
                    return f'{name} refused: {err}'
                self._done_req.add(name)
        for name, sent in self._pending.items():
            if inp.t - sent > self.p.request_timeout_s:
                return f'{name}: no reply'
        return ''

    def _lidar(self, inp: Inputs) -> str:
        """Lidar verdict on the rise ahead; notes why it is unsure."""
        if inp.scan_ahead is None or inp.scan_age_s > self.p.data_timeout_s:
            self._unsure = 'no scan to confirm the step'
            return ''
        verdict = lidar_verdict(rise_distance(inp.tof_points, self.p.stairs),
                                inp.scan_ahead, self.p.stairs)
        if verdict not in (STEP, WALL):
            self._unsure = 'step too near to confirm with the lidar'
        return verdict

    def step(self, inp: Inputs) -> Output:
        """Advance one control tick."""
        p, t = self.p, inp.t
        if self.stage in (DONE, ABORTED):
            return Output(stage=self.stage, finished=True,
                          success=self.stage == DONE, error=self.error)
        err = self._replies(inp)
        if err:
            return self._abort(err, t)
        if self.stage in (LINEUP, CONFIRM, CLIMB) and (
                inp.tof_ranges is None or inp.tof_age_s > p.data_timeout_s):
            if t - self._stage_t > p.data_timeout_s:
                return self._abort('no ToF data', t)
            return Output(stage=self.stage)
        out = Output(stage=self.stage)

        if self.stage == LINEUP:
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
                self._request(out, [REQ_STAIRS_GAIT, REQ_PAUSE_SLAM], t)
            elif t - self._stage_t > p.confirm_timeout_s:
                return self._abort(self._unsure, t)
        elif self.stage == SWITCH:
            if {REQ_STAIRS_GAIT, REQ_PAUSE_SLAM} <= self._done_req:
                self._go(CLIMB, t)
                self._heading_ref = inp.yaw
                self._climb_t = t
        elif self.stage == CLIMB:
            herr = _wrap(inp.yaw - self._heading_ref)
            why = abort_reason(herr, inp.pitch, t - self._climb_t, p.stairs)
            if why:
                return self._abort(why, t)
            if self._exit.update(inp.tof_points, inp.pitch):
                self._go(RETURN, t)
                self._request(out, [REQ_NORMAL_GAIT, REQ_RESUME_SLAM], t)
            else:
                out.vx = p.climb_speed_mps
                out.wz = max(-p.max_turn_rps,
                             min(p.max_turn_rps, -p.heading_gain * herr))
        elif self.stage == RETURN:
            if {REQ_NORMAL_GAIT, REQ_RESUME_SLAM} <= self._done_req:
                self._go(DONE, t)
                return Output(stage=DONE, finished=True, success=True)
        out.stage = self.stage
        return out
