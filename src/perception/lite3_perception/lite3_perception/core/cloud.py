"""
Buffer of recent lidar scans in a fixed frame (spec 9.2, step 1).

ROS-free. Each scan is stored already transformed into the fixed frame
(odom) at its own stamp, so scans taken while the robot moves line up.
Motion within one scan is ignored: at 0.5 m/s a 0.1 s scan smears 5 cm.
"""

from collections import deque
from typing import Deque, Tuple

import numpy as np


class CloudBuffer:
    """Recent scans with their stamps, oldest first."""

    def __init__(self, max_age_s: float) -> None:
        """Keep scans up to max_age_s older than the newest one."""
        self._max_age_s = max_age_s
        self._scans: Deque[Tuple[float, np.ndarray]] = deque()

    def __len__(self) -> int:
        """Return the number of scans held."""
        return len(self._scans)

    def clear(self) -> None:
        """Drop every scan."""
        self._scans.clear()

    def add(self, stamp: float, points: np.ndarray) -> None:
        """Add a scan (N x 3, fixed frame); a backwards stamp resets."""
        if self._scans and stamp < self._scans[-1][0]:
            self._scans.clear()
        self._scans.append((stamp, np.asarray(points, dtype=np.float32)))
        while self._scans and stamp - self._scans[0][0] > self._max_age_s:
            self._scans.popleft()

    def window(self, stamp: float, accumulation_s: float,
               lookahead_s: float) -> np.ndarray:
        """
        Points of the scans stamped in [stamp - accumulation_s, stamp + lookahead_s].

        Lidar stamps mark the start of a scan, so the scan that started just
        after an image is often still the closest in time.
        """
        parts = [pts for t, pts in self._scans
                 if stamp - accumulation_s <= t <= stamp + lookahead_s]
        if not parts:
            return np.zeros((0, 3), dtype=np.float32)
        return np.vstack(parts)

    def newest_stamp(self) -> float:
        """Stamp of the newest scan, or -inf if empty."""
        return self._scans[-1][0] if self._scans else float('-inf')
