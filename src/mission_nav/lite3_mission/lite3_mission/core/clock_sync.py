"""
Clock offset between a sensor's header stamps and the local ROS clock.

The Lite 3's own topics are stamped with a robot clock that is far behind
wall time (SPEC_MISSION_NAV.md section 2.11). The offset is estimated as the
smallest (receive time - stamp) seen in a sliding window: delivery delay is
never negative, so the minimum is the closest to the true offset.
"""

from collections import deque
from typing import Deque, Optional, Tuple


class OffsetEstimator:
    """Sliding-window minimum of receive_s - stamp_s."""

    def __init__(self, window_s: float, reset_s: float) -> None:
        """Create an estimator; samples older than window_s are forgotten."""
        if window_s <= 0.0 or reset_s <= 0.0:
            raise ValueError('window_s and reset_s must be positive')
        self._window_s = window_s
        self._reset_s = reset_s
        # (receive_s, sample) with samples increasing from front to back,
        # so the front is always the window minimum.
        self._samples: Deque[Tuple[float, float]] = deque()

    @property
    def offset(self) -> Optional[float]:
        """Return the offset estimate in seconds, or None before any sample."""
        return self._samples[0][1] if self._samples else None

    def update(self, receive_s: float, stamp_s: float) -> float:
        """Add one message's receive time and stamp; return the offset."""
        sample = receive_s - stamp_s
        current = self.offset
        if current is not None and abs(sample - current) > self._reset_s:
            # Clock jump (e.g. robot reboot): start again from this sample.
            self._samples.clear()
        while self._samples and self._samples[-1][1] >= sample:
            self._samples.pop()
        self._samples.append((receive_s, sample))
        while self._samples[0][0] < receive_s - self._window_s:
            self._samples.popleft()
        return self._samples[0][1]

    def correct(self, stamp_s: float) -> float:
        """Map a sensor stamp onto the local clock."""
        if self.offset is None:
            raise RuntimeError('no samples yet')
        return stamp_s + self.offset
