"""Yaw since entry: from the IMU orientation, or by integrating the gyro."""

import math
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


def quat_yaw(x: float, y: float, z: float, w: float) -> Optional[float]:
    """Yaw (rad, CCW positive) of a quaternion; None if it is not valid."""
    n = x * x + y * y + z * z + w * w
    if n < 0.5 or n > 1.5:          # all-zero: the IMU sends no orientation
        return None
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class OrientationHeading:
    """
    Yaw since entry from the IMU's orientation (robot, 2026-11-27).

    On the Lite 3, angular_velocity.z integrated to 0.7 deg over a turn
    that the orientation and the camera put at 8.5 deg; the orientation is
    used instead. Unwrapped, so turns past 180 deg stay continuous.
    """

    def __init__(self) -> None:
        """Start with the yaw unknown."""
        self.reset()

    def reset(self) -> None:
        """Start a new heading; unknown until the first valid sample."""
        self._yaw: Optional[float] = None
        self._last_raw: Optional[float] = None

    def add(self, x: float, y: float, z: float, w: float) -> None:
        """Add one orientation sample; invalid quaternions are ignored."""
        raw = quat_yaw(x, y, z, w)
        if raw is None:
            return
        if self._last_raw is None:
            self._yaw = 0.0
        else:
            d = raw - self._last_raw
            d = (d + math.pi) % (2.0 * math.pi) - math.pi
            self._yaw += d
        self._last_raw = raw

    @property
    def yaw(self) -> Optional[float]:
        """Yaw in radians since reset (CCW positive), None before a sample."""
        return self._yaw
