"""
What to do with a leg odometry sample that has no matching IMU sample.

After a link stall, the first leg odometry message can arrive just before
its IMU sample (seen on the robot, 2026-11-18). Publishing it with tilt 0
would tilt the height slice while walking, so such samples are skipped.
Only when no IMU match has been found for longer than fallback_s (IMU
really gone) is tilt 0 used, so position and TF keep flowing.
"""

from typing import Optional, Tuple

Tilt = Tuple[float, float]
LEVEL: Tilt = (0.0, 0.0)


class TiltFallback:
    """Skips unmatched samples until a run of misses exceeds fallback_s."""

    def __init__(self, fallback_s: float) -> None:
        """Fall back to level after fallback_s of unmatched samples."""
        if fallback_s < 0.0:
            raise ValueError('fallback_s must not be negative')
        self._fallback_s = fallback_s
        self._miss_start: Optional[float] = None

    def decide(self, stamp_s: float, tilt: Optional[Tilt]) -> Optional[Tilt]:
        """
        Return the tilt to publish for stamp_s, or None to skip the sample.

        tilt is the IMU match for the sample, or None if there is none.
        Stamps are robot-clock seconds; a backwards jump restarts the run.
        """
        if tilt is not None:
            self._miss_start = None
            return tilt
        if self._miss_start is None or stamp_s < self._miss_start:
            self._miss_start = stamp_s
        if stamp_s - self._miss_start > self._fallback_s:
            return LEVEL
        return None
