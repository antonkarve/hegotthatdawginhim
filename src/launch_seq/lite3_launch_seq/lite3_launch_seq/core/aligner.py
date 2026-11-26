"""
Alignment state machine and yaw controller (spec section 5).

Pure Python. The node calls step() at the control rate and publishes what it
returns. Contract limits from docs/SPEC.md 7.3 are enforced here.

Far from the target (more than near_px off centre) the yaw rate is
proportional to the error. Near it the robot nudges: one pulse at pulse_w
sized to the remaining error, then zero until a frame received settle_s
after the pulse shows the new error. Camera and robot delay make a
continuous command overshoot near the target, and a robot that ignores slow
rates stalls there (simulation sweep, 2026-11-26); judging only still frames
avoids both.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

# Same values as lite3_interfaces/LaunchStatus (checked by a test).
IDLE = 0
SEARCHING = 1
ALIGNING = 2
ALIGNED = 3
FAILED = 4

STATUS_NAMES = {IDLE: 'IDLE', SEARCHING: 'SEARCHING', ALIGNING: 'ALIGNING',
                ALIGNED: 'ALIGNED', FAILED: 'FAILED'}

# Contract caps (docs/SPEC.md 7.3). Config values above these are refused.
CONTRACT_MAX_W = 0.3
CONTRACT_MAX_ALIGN_S = 30.0
CONTRACT_MAX_YAW_DEG = 60.0


@dataclass(frozen=True)
class AlignerParams:
    """Controller and timing values from config/launch_seq.yaml."""

    kp: float                     # rad/s per half image width of error
    max_w: float                  # rad/s
    min_w: float                  # rad/s; smaller nonzero commands are raised
    tolerance_px: float
    hold_s: float
    detection_timeout_s: float
    min_confidence: float
    max_align_s: float
    max_yaw_deg: float
    yaw_margin_deg: float         # stop turning outward this close to the limit
    zero_burst_s: float           # zero commands after ALIGNED or FAILED
    near_px: float                # nudge within this; = tolerance_px: never
    pulse_w: float                # rad/s of a nudge; the robot must follow it
    pulse_gain: float             # fraction of the error angle one nudge turns
    pulse_max_s: float            # longest nudge
    settle_s: float               # still time after a nudge before judging
    fx_px: float                  # camera focal length, px (error to angle)

    def validate(self) -> None:
        """Raise ValueError if a value breaks the contract or is nonsense."""
        if not 0.0 < self.max_w <= CONTRACT_MAX_W:
            raise ValueError(f'max_w must be in (0, {CONTRACT_MAX_W}]')
        if not 0.0 <= self.min_w <= self.max_w:
            raise ValueError('min_w must be in [0, max_w]')
        if not 0.0 < self.max_align_s <= CONTRACT_MAX_ALIGN_S:
            raise ValueError(
                f'max_align_s must be in (0, {CONTRACT_MAX_ALIGN_S}]')
        if not 0.0 < self.max_yaw_deg <= CONTRACT_MAX_YAW_DEG:
            raise ValueError(
                f'max_yaw_deg must be in (0, {CONTRACT_MAX_YAW_DEG}]')
        if not 0.0 <= self.yaw_margin_deg < self.max_yaw_deg:
            raise ValueError('yaw_margin_deg must be in [0, max_yaw_deg)')
        if self.near_px < self.tolerance_px:
            raise ValueError('near_px must be at least tolerance_px')
        if not 0.0 < self.pulse_w <= self.max_w:
            raise ValueError('pulse_w must be in (0, max_w]')
        if not 0.0 < self.pulse_gain <= 1.5:
            raise ValueError('pulse_gain must be in (0, 1.5]')
        for name in ('kp', 'tolerance_px', 'hold_s', 'detection_timeout_s',
                     'zero_burst_s', 'pulse_max_s', 'settle_s', 'fx_px'):
            if getattr(self, name) <= 0.0:
                raise ValueError(f'{name} must be positive')


@dataclass(frozen=True)
class Observation:
    """The latest detection, timed by when the node received its frame."""

    received_s: float
    error_px: float               # centroid x minus image centre x
    confidence: float
    image_width: int


@dataclass(frozen=True)
class StepOutput:
    """What the node publishes after one control step."""

    status: int
    publish_cmd: bool             # False: publish nothing on cmd_vel
    angular_z: float
    error_px: float               # NaN when no fresh target
    confidence: float
    reason: str


class Aligner:
    """One alignment attempt per entry into STATE_LAUNCH_ALIGN."""

    def __init__(self, params: AlignerParams) -> None:
        """Validate the parameters and start in IDLE."""
        params.validate()
        self.p = params
        self.status = IDLE
        self._entry_s = 0.0
        self._hold_start: Optional[float] = None
        self._latched_s: Optional[float] = None
        self._latched_reason = ''
        self._pulse_end = -math.inf
        self._settle_end = -math.inf
        self._pulse_w = 0.0

    def _enter(self, now: float) -> None:
        self.status = SEARCHING
        self._entry_s = now
        self._hold_start = None
        self._latched_s = None
        self._latched_reason = ''
        self._pulse_end = -math.inf
        self._settle_end = -math.inf
        self._pulse_w = 0.0

    def _latch(self, now: float, status: int, reason: str) -> None:
        self.status = status
        self._latched_s = now
        self._latched_reason = reason

    def _fresh(self, now: float, obs: Optional[Observation]) -> bool:
        return (obs is not None
                and now - obs.received_s <= self.p.detection_timeout_s
                and obs.confidence >= self.p.min_confidence
                and math.isfinite(obs.error_px))

    def command_for(self, error_px: float, image_width: int,
                    yaw: float) -> float:
        """Yaw rate for an error, after the cap, floor and yaw limit."""
        if abs(error_px) <= self.p.tolerance_px:
            return 0.0
        # Positive error: target right of centre, so turn clockwise (-z).
        w = -self.p.kp * error_px / (image_width / 2.0)
        w = max(-self.p.max_w, min(self.p.max_w, w))
        if abs(w) < self.p.min_w:
            w = math.copysign(self.p.min_w, w)
        return self._within_limit(w, yaw)

    def _within_limit(self, w: float, yaw: float) -> float:
        """Zero a command that turns further out inside the yaw margin."""
        limit = math.radians(self.p.max_yaw_deg - self.p.yaw_margin_deg)
        if abs(yaw) >= limit and w * yaw > 0.0:
            return 0.0
        return w

    def _nudge(self, now: float, obs: Observation, yaw: float
               ) -> Tuple[float, str]:
        """Command near the target: pulse, then still until a new frame."""
        if now < self._pulse_end:
            if self._pulse_w * obs.error_px > 0.0:
                # The target is now on the side the nudge turns away from:
                # stop and look again.
                self._pulse_end = now
                self._settle_end = now + self.p.settle_s
                return 0.0, 'settling'
            return self._within_limit(self._pulse_w, yaw), 'nudging'
        if now < self._settle_end or obs.received_s < self._settle_end:
            return 0.0, 'settling'
        angle = abs(obs.error_px) / self.p.fx_px
        dur = min(self.p.pulse_max_s,
                  self.p.pulse_gain * angle / self.p.pulse_w)
        # Positive error: target right of centre, so turn clockwise (-z).
        self._pulse_w = -math.copysign(self.p.pulse_w, obs.error_px)
        self._pulse_end = now + dur
        self._settle_end = self._pulse_end + self.p.settle_s
        return self._within_limit(self._pulse_w, yaw), 'nudging'

    def step(self, now: float, in_launch_align: bool,
             obs: Optional[Observation], yaw: Optional[float],
             inputs_ok: bool = True) -> StepOutput:
        """
        Advance one control period.

        yaw is the heading change since entry in radians, None if unknown.
        inputs_ok is False when the image or IMU stream has gone quiet.
        """
        if not in_launch_align:
            self.status = IDLE
            return StepOutput(IDLE, False, 0.0, math.nan, 0.0,
                              'not in STATE_LAUNCH_ALIGN')
        if self.status == IDLE:
            self._enter(now)

        fresh = self._fresh(now, obs)
        err = obs.error_px if fresh else math.nan
        conf = obs.confidence if fresh else 0.0

        if self.status in (ALIGNED, FAILED):
            burst = now - self._latched_s < self.p.zero_burst_s
            return StepOutput(self.status, burst, 0.0, err, conf,
                              self._latched_reason)

        # The small tolerance absorbs float error in the radian round trip.
        if yaw is not None \
                and abs(math.degrees(yaw)) >= self.p.max_yaw_deg - 1e-6:
            self._latch(now, FAILED, 'yaw limit %.0f deg reached'
                        % self.p.max_yaw_deg)
            return StepOutput(FAILED, True, 0.0, err, conf,
                              self._latched_reason)
        if now - self._entry_s >= self.p.max_align_s:
            self._latch(now, FAILED, 'not aligned within %.0f s'
                        % self.p.max_align_s)
            return StepOutput(FAILED, True, 0.0, err, conf,
                              self._latched_reason)

        if not inputs_ok or yaw is None:
            self._hold_start = None
            reason = 'camera or IMU input stale' if not inputs_ok \
                else 'heading unknown (no IMU yet)'
            status = ALIGNING if fresh else SEARCHING
            self.status = status
            return StepOutput(status, True, 0.0, err, conf, reason)

        if not fresh:
            self._hold_start = None
            self.status = SEARCHING
            return StepOutput(SEARCHING, True, 0.0, err, conf,
                              'target not detected')

        self.status = ALIGNING
        if abs(err) <= self.p.tolerance_px:
            # A frame from before the robot stopped does not count.
            if now < self._settle_end or obs.received_s < self._settle_end:
                self._hold_start = None
                return StepOutput(ALIGNING, True, 0.0, err, conf,
                                  'settling')
            if self._hold_start is None:
                self._hold_start = now
            if now - self._hold_start >= self.p.hold_s:
                self._latch(now, ALIGNED, 'centred within %.0f px for %.1f s'
                            % (self.p.tolerance_px, self.p.hold_s))
                return StepOutput(ALIGNED, True, 0.0, err, conf,
                                  self._latched_reason)
            return StepOutput(ALIGNING, True, 0.0, err, conf,
                              'centred, holding')
        self._hold_start = None
        if abs(err) <= self.p.near_px:
            w, reason = self._nudge(now, obs, yaw)
            if w == 0.0 and reason == 'nudging':
                reason = 'at yaw limit margin'
            return StepOutput(ALIGNING, True, w, err, conf, reason)
        w = self.command_for(err, obs.image_width, yaw)
        reason = 'turning' if w != 0.0 else 'at yaw limit margin'
        return StepOutput(ALIGNING, True, w, err, conf, reason)
