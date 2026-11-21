"""
Pose-jump guard for the reporter (spec 10.1).

ROS-free. A SLAM failure shows as the robot's arena pose running away far
faster than the robot can walk; cell queries and votes made from such a
pose land in cells that do not exist. A step of at least min_jump_m at
more than max_speed_mps marks the pose untrusted; it is trusted again
after hold_s without another such step.
"""

import math
from typing import Optional, Tuple

LOST = 'lost'
REGAINED = 'regained'


class PoseGuard:
    """Tracks whether the robot's pose can be trusted."""

    def __init__(self, max_speed_mps: float, min_jump_m: float,
                 hold_s: float) -> None:
        """Set the thresholds."""
        self.max_speed = max_speed_mps
        self.min_jump = min_jump_m
        self.hold = hold_s
        self._last: Optional[Tuple[float, float, float]] = None
        self._jump_t: Optional[float] = None
        self.trusted = True
        self.last_jump: Tuple[float, float] = (0.0, 0.0)   # (m, m/s)

    def update(self, t: float, x: float, y: float) -> Optional[str]:
        """Add a pose sample; return LOST or REGAINED on a change."""
        last, self._last = self._last, (t, x, y)
        event = None
        if last is not None and t > last[0]:
            step = math.hypot(x - last[1], y - last[2])
            speed = step / (t - last[0])
            if step >= self.min_jump and speed > self.max_speed:
                self._jump_t = t
                self.last_jump = (step, speed)
                if self.trusted:
                    self.trusted = False
                    event = LOST
        if not self.trusted and self._jump_t is not None and \
                t - self._jump_t >= self.hold:
            self.trusted = True
            event = REGAINED
        return event
