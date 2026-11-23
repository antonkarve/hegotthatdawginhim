"""
Lost cameras and the fallback camera's rate (spec 6.1, 6.3).

When watched cameras (the side cameras) stop sending frames, the compute
they leave is given to a fallback camera (the front camera): its rate
becomes rates[n - 1] with n cameras lost.
"""

from typing import Dict, FrozenSet, Iterable, Optional, Sequence


class FrameWatch:
    """
    Which cameras have stopped sending frames.

    A camera is lost when its last frame is older than lost_s, or when it
    has sent none startup_s after the watch started.
    """

    def __init__(self, names: Iterable[str], lost_s: float,
                 startup_s: float, start: float) -> None:
        """Watch the named cameras from time start."""
        self.lost_s = lost_s
        self.startup_s = startup_s
        self.start = start
        self._last: Dict[str, Optional[float]] = {n: None for n in names}

    def seen(self, name: str, now: float) -> None:
        """Record a frame from a camera; unwatched names are ignored."""
        if name in self._last:
            self._last[name] = now

    def lost(self, now: float) -> FrozenSet[str]:
        """Return the cameras lost at time now."""
        out = set()
        for name, last in self._last.items():
            if last is None:
                if now - self.start > self.startup_s:
                    out.add(name)
            elif now - last > self.lost_s:
                out.add(name)
        return frozenset(out)


def fallback_rate(base_hz: float, rates_hz: Sequence[float],
                  n_lost: int) -> float:
    """Rate of the fallback camera with n_lost watched cameras lost."""
    if n_lost <= 0 or not rates_hz:
        return base_hz
    return rates_hz[min(n_lost, len(rates_hz)) - 1]
