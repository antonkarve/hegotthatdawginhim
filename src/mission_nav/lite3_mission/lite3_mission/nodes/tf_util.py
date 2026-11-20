"""Planar TF lookups shared by the lite3_mission nodes."""

from typing import Optional

from rclpy.time import Time
from tf2_ros import Buffer, TransformException

from lite3_mission.core.frames import rpy_from_quat
from lite3_mission.core.grid import Transform2D


def lookup_2d(buffer: Buffer, parent: str,
              child: str) -> Optional[Transform2D]:
    """Return the latest parent -> child transform as (x, y, yaw), or None."""
    try:
        t = buffer.lookup_transform(parent, child, Time())
    except TransformException:
        return None
    q = t.transform.rotation
    _, _, yaw = rpy_from_quat((q.x, q.y, q.z, q.w))
    return Transform2D(t.transform.translation.x,
                       t.transform.translation.y, yaw)
