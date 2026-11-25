"""Yaw since entry from integrating the gyro's z rate (spec section 6)."""

from typing import Optional


class GyroHeading:
    """Trapezoidal integration of angular_velocity.z, reset on entry."""

    def __init__(self, bias_z: float, max_dt_s: float) -> None:
        """Set the fixed gyro bias (rad/s) and the largest dt integrated."""
        self._bias = bias_z
        self._max_dt = max_dt_s
        self._yaw: Optional[float] = None
        self._last_t: Optional[float] = None
        self._last_w = 0.0
        self.gaps = 0

    def reset(self) -> None:
        """Start a new integration; yaw is unknown until the first sample."""
        self._yaw = None
        self._last_t = None
        self.gaps = 0

    def add(self, t_s: float, wz: float) -> None:
        """Add one gyro sample (time in seconds, rate in rad/s)."""
        w = wz - self._bias
        if self._yaw is None or self._last_t is None:
            self._yaw = 0.0
        else:
            dt = t_s - self._last_t
            if dt <= 0.0:
                return
            if dt > self._max_dt:
                # A gap: the rotation during it is unknown. Count it; the
                # node treats a long silence as an input fault.
                self.gaps += 1
            else:
                self._yaw += 0.5 * (w + self._last_w) * dt
        self._last_t = t_s
        self._last_w = w

    @property
    def yaw(self) -> Optional[float]:
        """Yaw in radians since reset (CCW positive), None before a sample."""
        return self._yaw
