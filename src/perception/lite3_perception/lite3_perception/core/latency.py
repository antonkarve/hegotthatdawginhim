"""
Detection latency statistics (spec 6.8).

ROS-free. The arrival time of a detection message minus its image stamp,
both on the receiving machine's clock, so offloading the detector to the
workstation needs no clock sync to be measured.
"""

import threading
from typing import List, Tuple


class LatencyStats:
    """Collects latencies; summary() returns and clears them."""

    def __init__(self) -> None:
        """Start empty."""
        self._values: List[float] = []
        self._lock = threading.Lock()

    def add(self, arrival_s: float, stamp_s: float) -> None:
        """Record one message's arrival minus its image stamp."""
        with self._lock:
            self._values.append(arrival_s - stamp_s)

    def summary(self) -> Tuple[int, float, float]:
        """(count, median s, p95 s) since the last call; zeros if none."""
        with self._lock:
            values, self._values = sorted(self._values), []
        if not values:
            return 0, 0.0, 0.0
        n = len(values)
        return n, values[n // 2], values[min(n - 1, int(0.95 * n))]

    def text(self) -> str:
        """Log fragment, clearing the values."""
        n, med, p95 = self.summary()
        if not n:
            return 'detection latency: none'
        return (f'detection latency median {1000 * med:.0f} ms, p95 '
                f'{1000 * p95:.0f} ms ({n})')
