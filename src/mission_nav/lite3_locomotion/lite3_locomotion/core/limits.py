"""
Velocity limits, watchdog, stop detection and ToF stop check (spec C4, C5).

Plan P2 decisions P2-D5 to P2-D8. ROS-free; times are seconds on any
monotonic clock the caller chooses.
"""

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

from lite3_mission_nav_common.stillness import StoppedDetector  # noqa: F401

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


def no_reverse_at_start(vx: float, cell: Optional[Tuple[int, int]],
                        start_cell: Tuple[int, int] = (0, 0)) -> float:
    """
    Return vx with any backward motion removed in the start cell.

    Owner, 2026-11-26 (run10, run11: Nav2's back-up recovery reversed the
    robot 0.30 m from its start pose into the wall behind): the robot never
    reverses from where it starts, whatever asks for it. Without a known
    cell (no arena pose yet) backward motion is refused as well.
    """
    if vx < 0.0 and (cell is None or tuple(cell) == tuple(start_cell)):
        return 0.0
    return vx


def launch_yaw(angular_z: float, max_rps: float) -> float:
    """
    Return launch_seq's yaw rate as passed on (SPEC 7.3 launch commands).

    Clamped to max_rps; not finite gives 0. Every other field of the
    command is dropped by the caller.
    """
    if not math.isfinite(angular_z):
        return 0.0
    return _clip(angular_z, max_rps)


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
