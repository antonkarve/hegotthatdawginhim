"""
Planar speed from successive odometry poses (ROS-free).

The Lite 3's leg odometry holds its last twist when the robot stops (robot
session 2026-11-20: 0.059 m/s reported for 12.6 s while the pose did not
move), so "is the robot still?" is judged from pose change instead.
"""

from collections import deque
import math
from typing import Deque, Optional, Tuple


class PoseSpeed:
    """Speed over the last window_s of poses."""

    def __init__(self, window_s: float) -> None:
        if window_s <= 0.0:
            raise ValueError('window_s must be positive')
        self._window = window_s
        self._poses: Deque[Tuple[float, float, float]] = deque()

    def update(self, t: float, x: float, y: float) -> Optional[float]:
        """
        Add a pose; return the speed over the window, or None.

        None until the poses span at least half the window. A clock jump
        backwards restarts the history.
        """
        if self._poses and t < self._poses[-1][0]:
            self._poses.clear()
        self._poses.append((t, x, y))
        while len(self._poses) > 2 and t - self._poses[1][0] >= self._window:
            self._poses.popleft()
        t0, x0, y0 = self._poses[0]
        span = t - t0
        if span < 0.5 * self._window:
            return None
        return math.hypot(x - x0, y - y0) / span
