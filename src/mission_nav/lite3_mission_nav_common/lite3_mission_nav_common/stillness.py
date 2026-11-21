"""
Stillness detection from a measured planar speed. ROS-free.

Shared by the locomotion manager (C4: gait switches only from a stop) and
the arena frame node (take map -> arena only while the robot stands still).
"""

import math
from typing import Optional


class StoppedDetector:
    """
    True once the measured speed has stayed below a threshold for hold_s.

    Never True when the last measurement is older than max_age_s: without
    fresh odometry the robot may be moving (C4 must fail safe).
    """

    def __init__(self, speed_threshold_mps: float, hold_s: float,
                 max_age_s: float) -> None:
        """Check the limits and start with no measurement."""
        if speed_threshold_mps <= 0.0 or hold_s < 0.0 or max_age_s <= 0.0:
            raise ValueError('need speed_threshold_mps > 0, hold_s >= 0, '
                             'max_age_s > 0')
        self._threshold = speed_threshold_mps
        self._hold_s = hold_s
        self._max_age_s = max_age_s
        self._below_since: Optional[float] = None
        self._last_update: Optional[float] = None

    def update(self, t: float, speed_mps: float) -> None:
        """Feed a speed measurement taken at time t."""
        self._last_update = t
        if math.isfinite(speed_mps) and abs(speed_mps) < self._threshold:
            if self._below_since is None or t < self._below_since:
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
