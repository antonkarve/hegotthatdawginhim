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
    """
    Recent scans with their stamps, oldest first.

    Scans inside a pinned stamp window outlive max_age_s, up to pin_age_s:
    a scene box request pins the scans around its frame so the boxes,
    which can come back 30 s later, are still placed (10.9, 2026-11-27).
    """

    def __init__(self, max_age_s: float, pin_age_s: float = 0.0) -> None:
        """Keep scans max_age_s, pinned ones pin_age_s, behind the newest."""
        self._max_age_s = max_age_s
        self._pin_age_s = pin_age_s
        self._scans: Deque[Tuple[float, np.ndarray]] = deque()
        self._kept: Deque[Tuple[float, np.ndarray]] = deque()
        self._pins: Deque[Tuple[float, float]] = deque()

    def __len__(self) -> int:
        """Return the number of scans held."""
        return len(self._scans) + len(self._kept)

    def clear(self) -> None:
        """Drop every scan and pin."""
        self._scans.clear()
        self._kept.clear()
        self._pins.clear()

    def pin(self, start: float, end: float) -> None:
        """Keep the scans stamped in [start, end] for pin_age_s."""
        if self._pin_age_s > 0:
            self._pins.append((start, end))

    def _pinned(self, stamp: float) -> bool:
        return any(a <= stamp <= b for a, b in self._pins)

    def add(self, stamp: float, points: np.ndarray) -> None:
        """Add a scan (N x 3, fixed frame); a backwards stamp resets."""
        newest = self.newest_stamp()
        if newest != float('-inf') and stamp < newest:
            self.clear()
        self._scans.append((stamp, np.asarray(points, dtype=np.float32)))
        while self._scans and stamp - self._scans[0][0] > self._max_age_s:
            old = self._scans.popleft()
            if self._pinned(old[0]) and stamp - old[0] <= self._pin_age_s:
                self._kept.append(old)
        while self._pins and stamp - self._pins[0][1] > self._pin_age_s:
            self._pins.popleft()
        while self._kept and stamp - self._kept[0][0] > self._pin_age_s:
            self._kept.popleft()

    def window(self, stamp: float, accumulation_s: float,
               lookahead_s: float) -> np.ndarray:
        """
        Points of the scans stamped in [stamp - accumulation_s, stamp + lookahead_s].

        Lidar stamps mark the start of a scan, so the scan that started just
        after an image is often still the closest in time.
        """
        parts = [pts for t, pts in list(self._kept) + list(self._scans)
                 if stamp - accumulation_s <= t <= stamp + lookahead_s]
        if not parts:
            return np.zeros((0, 3), dtype=np.float32)
        return np.vstack(parts)

    def newest_stamp(self) -> float:
        """Stamp of the newest scan, or -inf if empty."""
        if self._scans:
            return self._scans[-1][0]
        return self._kept[-1][0] if self._kept else float('-inf')
