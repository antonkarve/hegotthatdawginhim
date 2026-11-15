"""
Recent IMU roll/pitch samples, looked up by the nearest robot-clock stamp.

Leg odometry and IMU share the robot clock, so the odometry bridge pairs
them by stamp. Samples may arrive out of order; a backwards clock jump
(robot reboot) drops everything stored, so the buffer stays bounded.
"""

from bisect import bisect_left, insort
from typing import List, Optional, Tuple


class TiltBuffer:
    """Time-sorted (stamp, roll, pitch) samples covering horizon_s."""

    def __init__(self, horizon_s: float) -> None:
        """Keep samples up to horizon_s older than the newest one."""
        if horizon_s <= 0.0:
            raise ValueError('horizon_s must be positive')
        self._horizon_s = horizon_s
        self._samples: List[Tuple[float, float, float]] = []

    def __len__(self) -> int:
        """Return the number of stored samples."""
        return len(self._samples)

    def add(self, stamp_s: float, roll: float, pitch: float) -> None:
        """Store one sample; drop samples outside the horizon."""
        if self._samples and stamp_s < self._samples[-1][0] - self._horizon_s:
            # Clock went backwards by more than the horizon: old data is
            # from a previous clock epoch and can never match again.
            self._samples.clear()
        insort(self._samples, (stamp_s, roll, pitch))
        cutoff = self._samples[-1][0] - self._horizon_s
        drop = bisect_left(self._samples, (cutoff,))
        if drop:
            del self._samples[:drop]

    def tilt_at(self, stamp_s: float,
                max_gap_s: float) -> Optional[Tuple[float, float]]:
        """Return (roll, pitch) nearest to stamp_s, or None if too far."""
        if not self._samples:
            return None
        i = bisect_left(self._samples, (stamp_s,))
        candidates = self._samples[max(i - 1, 0):i + 1]
        best = min(candidates, key=lambda s: abs(s[0] - stamp_s))
        if abs(best[0] - stamp_s) > max_gap_s:
            return None
        return best[1], best[2]
