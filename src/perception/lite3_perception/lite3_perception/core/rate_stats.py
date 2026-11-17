"""Message rate statistics from header stamps or receive times."""

from dataclasses import dataclass
import statistics
import struct
from typing import Optional, Sequence, Tuple

# CDR encapsulation identifiers (first two bytes of a serialized message).
_CDR_BE = b'\x00\x00'
_CDR_LE = b'\x00\x01'


@dataclass(frozen=True)
class RateStats:
    """Summary of a sequence of times in seconds."""

    count: int
    span_s: float
    mean_hz: float
    median_interval_s: float
    max_gap_s: float
    backwards: int

    def format(self) -> str:
        """One-line human-readable summary."""
        return (f'n={self.count} span={self.span_s:.2f}s '
                f'mean={self.mean_hz:.2f}Hz '
                f'median_dt={self.median_interval_s * 1000:.1f}ms '
                f'max_gap={self.max_gap_s * 1000:.1f}ms '
                f'backwards={self.backwards}')


def rate_stats(times: Sequence[float]) -> Optional[RateStats]:
    """
    Compute rate statistics; None for fewer than two times.

    The mean rate is (count - 1) / span, which is exact for evenly spaced
    times. Intervals that go backwards are counted and left out of the
    median and maximum gap.
    """
    if len(times) < 2:
        return None
    intervals = [b - a for a, b in zip(times[:-1], times[1:])]
    forward = [d for d in intervals if d >= 0.0]
    backwards = len(intervals) - len(forward)
    span = max(times) - min(times)
    return RateStats(
        count=len(times),
        span_s=span,
        mean_hz=(len(times) - 1) / span if span > 0 else float('inf'),
        median_interval_s=statistics.median(forward) if forward else 0.0,
        max_gap_s=max(forward) if forward else 0.0,
        backwards=backwards,
    )


def stamp_from_cdr(data: bytes) -> Tuple[int, int]:
    """
    Read (sec, nanosec) of a leading std_msgs/Header from serialized CDR.

    Works for any message whose first field is a Header, without
    deserializing the rest (large images stay cheap).
    """
    if len(data) < 12:
        raise ValueError('message too short for a header stamp')
    kind = data[:2]
    if kind == _CDR_LE:
        fmt = '<iI'
    elif kind == _CDR_BE:
        fmt = '>iI'
    else:
        raise ValueError(f'unknown CDR encapsulation {kind!r}')
    return struct.unpack_from(fmt, data, 4)
