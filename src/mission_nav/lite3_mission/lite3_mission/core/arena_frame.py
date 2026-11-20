"""
The arena frame (docs/SPEC.md 6.1).

ROS-free. The robot stands on the organiser-marked start pose when the
transform is taken; map -> arena is that pose with roll, pitch and z dropped,
so arena z = 0 is the floor and +X is the initial forward direction.
"""

import math
from typing import Optional

from lite3_mission.core.grid import Transform2D


def arena_from_start_pose(x: float, y: float, yaw: float) -> Transform2D:
    """Return map -> arena (the arena origin in map) from the start pose."""
    return Transform2D(x, y, math.atan2(math.sin(yaw), math.cos(yaw)))


class StationaryDetector:
    """True once planar speed has stayed below a threshold for hold_s."""

    def __init__(self, speed_threshold: float, hold_s: float) -> None:
        if speed_threshold <= 0.0 or hold_s < 0.0:
            raise ValueError('speed_threshold > 0 and hold_s >= 0 required')
        self._threshold = speed_threshold
        self._hold_s = hold_s
        self._still_since: Optional[float] = None

    def update(self, t: float, speed: float) -> bool:
        """Feed one speed sample at time t; return whether stationary."""
        if not math.isfinite(speed) or abs(speed) >= self._threshold:
            self._still_since = None
            return False
        if self._still_since is None or t < self._still_since:
            self._still_since = t
        return t - self._still_since >= self._hold_s
