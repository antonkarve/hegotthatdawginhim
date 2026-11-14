"""
Frame maths for the odometry bridge (REP 103/105, ZYX Euler angles).

The base_link orientation in odom is Rz(yaw) * Ry(pitch) * Rx(roll). It is
split into odom -> base_footprint (x, y, yaw) and base_footprint -> base_link
(z, pitch, roll), so base_footprint stays level at floor height.
"""

import math
from dataclasses import dataclass
from typing import Tuple

Quaternion = Tuple[float, float, float, float]  # x, y, z, w


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Return the quaternion for ZYX Euler angles in radians."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def rpy_from_quat(q: Quaternion) -> Tuple[float, float, float]:
    """Return ZYX Euler angles (roll, pitch, yaw) in radians."""
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


@dataclass(frozen=True)
class FootprintPose:
    """Pose of base_footprint in odom: planar position and heading."""

    x: float
    y: float
    yaw: float

    def quaternion(self) -> Quaternion:
        """Return the heading as a quaternion."""
        return quat_from_rpy(0.0, 0.0, self.yaw)


@dataclass(frozen=True)
class BaseOffset:
    """Pose of base_link relative to base_footprint: height and tilt."""

    z: float
    roll: float
    pitch: float

    def quaternion(self) -> Quaternion:
        """Return the tilt as a quaternion."""
        return quat_from_rpy(self.roll, self.pitch, 0.0)


def split_pose(x: float, y: float, z: float, yaw: float,
               roll: float, pitch: float) -> Tuple[FootprintPose, BaseOffset]:
    """Split a full base_link pose into footprint and base offset parts."""
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    return FootprintPose(x, y, yaw), BaseOffset(z, roll, pitch)
