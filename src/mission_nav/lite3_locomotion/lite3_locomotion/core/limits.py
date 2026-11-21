"""
Velocity limits, watchdog, stop detection and ToF stop check (spec C4, C5).

Plan P2 decisions P2-D5 to P2-D8. ROS-free; times are seconds on any
monotonic clock the caller chooses.
"""

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

Velocity = Tuple[float, float, float]   # (linear x m/s, linear y m/s, angular z rad/s)
ZERO: Velocity = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Limits:
    """Speed limits applied to every command (C5)."""

    max_linear_mps: float
    max_lateral_mps: float
    max_angular_rps: float
    terrain_max_speed_mps: float


def _clip(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def clamp(cmd: Velocity, limits: Limits, on_terrain: bool) -> Velocity:
    """
    Clamp a command per axis; on terrain also cap the planar speed.

    Any non-finite component makes the whole command zero.
    """
    if not all(math.isfinite(v) for v in cmd):
        return ZERO
    vx = _clip(cmd[0], limits.max_linear_mps)
    vy = _clip(cmd[1], limits.max_lateral_mps)
    wz = _clip(cmd[2], limits.max_angular_rps)
    if on_terrain:
        speed = math.hypot(vx, vy)
        if speed > limits.terrain_max_speed_mps:
            scale = limits.terrain_max_speed_mps / speed
            vx, vy = vx * scale, vy * scale
    return (vx, vy, wz)


class Watchdog:
    """Expires when no input has been fed for longer than timeout_s."""

    def __init__(self, timeout_s: float) -> None:
        self._timeout_s = timeout_s
        self._last: Optional[float] = None

    def feed(self, t: float) -> None:
        """Record an input at time t."""
        self._last = t

    def expired(self, t: float) -> bool:
        """Return True if never fed or the last input is older than the timeout."""
        return self._last is None or t - self._last > self._timeout_s


class StoppedDetector:
    """
    True once the measured speed has stayed below a threshold for hold_s.

    Never True when the last measurement is older than max_age_s: without
    fresh odometry the robot may be moving (C4 must fail safe).
    """

    def __init__(self, speed_threshold_mps: float, hold_s: float,
                 max_age_s: float) -> None:
        self._threshold = speed_threshold_mps
        self._hold_s = hold_s
        self._max_age_s = max_age_s
        self._below_since: Optional[float] = None
        self._last_update: Optional[float] = None

    def update(self, t: float, speed_mps: float) -> None:
        """Feed a speed measurement taken at time t."""
        self._last_update = t
        if math.isfinite(speed_mps) and abs(speed_mps) < self._threshold:
            if self._below_since is None:
                self._below_since = t
        else:
            self._below_since = None

    def stopped(self, t: float) -> bool:
        """Return True if below the threshold for hold_s, with fresh data."""
        if self._last_update is None or \
                t - self._last_update > self._max_age_s:
            return False
        return self._below_since is not None and \
            t - self._below_since >= self._hold_s


def tof_blocked(ranges: Optional[Sequence[Sequence[float]]],
                rows: Sequence[int], threshold_m: float,
                age_s: float, max_age_s: float) -> bool:
    """
    Return True if the ToF check should stop the robot.

    Stops on missing or stale data, or on any valid range in the given rows
    below threshold_m. Non-finite or non-positive ranges are invalid zones
    and ignored.
    """
    if ranges is None or age_s > max_age_s:
        return True
    for r in rows:
        if r < 0 or r >= len(ranges):
            continue
        for value in ranges[r]:
            if math.isfinite(value) and 0.0 < value < threshold_m:
                return True
    return False
