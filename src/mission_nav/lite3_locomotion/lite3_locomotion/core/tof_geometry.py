"""
ToF zone geometry (PLAN_P4_MISSION_NAV.md, decision P4-D4). ROS-free.

The 8 x 8 (or 4 x 4) zones are taken as evenly spaced over the field of view,
row 0 at the top and column 0 on the sensor's left (UNVERIFIED; checked in
P4 G3). Sensor frame: x along the boresight, y left, z up. The sensor sits
at mount_xyz in base_link, pitched down by mount_pitch (rotation about y,
positive nose down, as in REP 103).

Whether the sensor reports the distance along each zone's ray or along the
boresight (perpendicular distance) is UNVERIFIED: `radial` selects it.

Also a small ray caster (floor plus box steps) for tests and simulation.
"""

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np

Vec = Tuple[float, float, float]


@dataclass(frozen=True)
class ToFMount:
    """Sensor placement and optics."""

    xyz: Vec                     # in base_link, m
    pitch: float                 # rad, positive nose down
    fov: float = math.radians(60.0)
    side: int = 8                # zones per row
    radial: bool = True          # distance along the zone ray


def zone_rays(mount: ToFMount) -> np.ndarray:
    """Return unit ray directions per zone in the sensor frame, (n, 3)."""
    step = mount.fov / mount.side
    rays = []
    for r in range(mount.side):
        el = mount.fov / 2 - (r + 0.5) * step
        for c in range(mount.side):
            az = mount.fov / 2 - (c + 0.5) * step
            d = np.array([1.0, math.tan(az), math.tan(el)])
            rays.append(d / np.linalg.norm(d))
    return np.array(rays)


def _rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def level_rotation(roll: float, pitch: float) -> np.ndarray:
    """Return R taking base_link vectors to the levelled frame."""
    return _rot_y(pitch) @ _rot_x(roll)


def points_level(ranges: Sequence[float], mount: ToFMount, roll: float,
                 pitch: float, base_height: float) -> np.ndarray:
    """
    Return zone points in the levelled frame under the robot, (n, 3).

    x forward, y left (heading kept), z above the floor under the feet.
    Invalid zones (NaN) give NaN rows.
    """
    rays = zone_rays(mount)
    r = np.asarray(ranges, dtype=float)
    if not mount.radial:
        r = r / rays[:, 0]            # boresight distance -> along the ray
    p_sensor = rays * r[:, None]
    p_base = p_sensor @ _rot_y(mount.pitch).T + np.asarray(mount.xyz)
    p = p_base @ level_rotation(roll, pitch).T
    p[:, 2] += base_height
    return p


@dataclass(frozen=True)
class Box:
    """Axis-aligned step in the levelled frame: x0..x1, y0..y1, top z."""

    x0: float
    x1: float
    y0: float
    y1: float
    top: float


def cast(mount: ToFMount, roll: float, pitch: float, base_height: float,
         boxes: Sequence[Box] = (), floor_z: float = 0.0,
         max_range: float = 3.5) -> List[float]:
    """Ray-cast the zones against a floor and box steps; NaN past range."""
    rays = zone_rays(mount)
    rot = level_rotation(roll, pitch) @ _rot_y(mount.pitch)
    origin = level_rotation(roll, pitch) @ np.asarray(mount.xyz)
    origin = origin + np.array([0.0, 0.0, base_height])
    out = []
    for d_s in rays:
        d = rot @ d_s
        best = math.inf
        if d[2] < -1e-9:
            best = (floor_z - origin[2]) / d[2]
        for b in boxes:
            best = min(best, _hit_box(origin, d, b, floor_z))
        if not mount.radial and math.isfinite(best):
            best *= d_s[0]
        out.append(best if 0 < best <= max_range else math.nan)
    return out


def _hit_box(o: np.ndarray, d: np.ndarray, b: Box, floor_z: float) -> float:
    lo = np.array([b.x0, b.y0, floor_z])
    hi = np.array([b.x1, b.y1, b.top])
    t0, t1 = -math.inf, math.inf
    for i in range(3):
        if abs(d[i]) < 1e-12:
            if o[i] < lo[i] or o[i] > hi[i]:
                return math.inf
            continue
        a, c = (lo[i] - o[i]) / d[i], (hi[i] - o[i]) / d[i]
        t0, t1 = max(t0, min(a, c)), min(t1, max(a, c))
    return t0 if t1 >= t0 > 0 else math.inf
