"""
Keeps leg-odometry position continuous across estimator switches. ROS-free.

The Lite 3 changes its leg-odometry estimator when it enters or leaves the
AI state, and the reported position jumps in one sample while the robot
stands still: 0.36 m at enter AI and 0.47 m at exit AI (back to the pre-AI
position) in the AI walk of 2026-11-21, and 2.70 m to (0, 0) at the first
AI entry in `walk_cells__2026-11-20`. The heading, from the IMU, does not
jump. Passed on, a jump moves `odom -> base_footprint` by its length.

A step longer than the robot could walk in the time between two samples is
taken as such a switch and added to an offset, so the output carries on
from where it was.
"""

import math
from typing import Optional, Tuple


class JumpFilter:
    """Removes position jumps from a stream of (stamp, x, y) samples."""

    def __init__(self, max_speed_mps: float, margin_m: float) -> None:
        """Jump: a step over max_speed_mps * dt + margin_m."""
        if max_speed_mps <= 0.0 or margin_m < 0.0:
            raise ValueError('max_speed_mps > 0 and margin_m >= 0')
        self._max_speed = max_speed_mps
        self._margin = margin_m
        self._last: Optional[Tuple[float, float, float]] = None
        self.offset = (0.0, 0.0)
        self.jumps = 0
        self.last_jump_m = 0.0

    def update(self, t: float, x: float, y: float) -> Tuple[float, float]:
        """
        Add a raw sample; return the continuous position.

        t is the sample's own clock in seconds. A backwards stamp (robot
        reboot) allows no motion, so a position reset with it is removed too.
        """
        if self._last is not None:
            t0, x0, y0 = self._last
            dx, dy = x - x0, y - y0
            step = math.hypot(dx, dy)
            if step > self._max_speed * max(t - t0, 0.0) + self._margin:
                self.offset = (self.offset[0] - dx, self.offset[1] - dy)
                self.jumps += 1
                self.last_jump_m = step
        self._last = (t, x, y)
        return x + self.offset[0], y + self.offset[1]
