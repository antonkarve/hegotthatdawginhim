"""
The arena frame (docs/SPEC.md 6.1).

ROS-free. The robot stands on the organiser-marked start pose when the
transform is taken; map -> arena is that pose with roll, pitch and z dropped,
so arena z = 0 is the floor and +X is the initial forward direction.

Refinement (owner, 2026-11-21; docs/SPEC.md 6.1 change proposed): the start
pose can be off the arena axes (17 deg seen in the 2026-11-20 data session),
which breaks the cell grid, so the frame can be snapped to the walls seen
around the start: yaw to the dominant wall direction, position so walls lie
on cell boundaries, each only within set limits.
"""

from dataclasses import dataclass
import math
from typing import Dict, Optional, Tuple

import numpy as np

from lite3_mission.core.grid import Transform2D


def arena_from_start_pose(x: float, y: float, yaw: float) -> Transform2D:
    """Return map -> arena (the arena origin in map) from the start pose."""
    return Transform2D(x, y, math.atan2(math.sin(yaw), math.cos(yaw)))


class StationaryDetector:
    """True once planar speed has stayed below a threshold for hold_s."""

    def __init__(self, speed_threshold: float, hold_s: float) -> None:
        if speed_threshold <= 0.0 or hold_s < 0.0:
            raise ValueError('speed_threshold > 0 and hold_s >= 0 required')
        self._threshold = speed_threshold
        self._hold_s = hold_s
        self._still_since: Optional[float] = None

    def update(self, t: float, speed: float) -> bool:
        """Feed one speed sample at time t; return whether stationary."""
        if not math.isfinite(speed) or abs(speed) >= self._threshold:
            self._still_since = None
            return False
        if self._still_since is None or t < self._still_since:
            self._still_since = t
        return t - self._still_since >= self._hold_s


@dataclass(frozen=True)
class RefineParams:
    """Limits for snapping the arena frame to the walls (owner, 2026-11-21)."""

    pitch: float                # cell pitch (m)
    radius_m: float             # use wall points within this of the start
    max_yaw_rad: float          # largest yaw correction applied
    max_shift_m: float          # largest position correction applied (per axis)
    min_points: int             # fewest wall points needed to refine
    yaw_step_rad: float = math.radians(0.25)


def dominant_wall_yaw(xs: np.ndarray, ys: np.ndarray, near_yaw: float,
                      max_dev: float, step: float,
                      resolution: float) -> float:
    """
    Return the wall direction closest to near_yaw (within max_dev).

    Walls on a grid line up along two perpendicular axes, so the direction
    is where the points' projections onto both axes are sharpest (largest
    sum of squared histogram counts at the map resolution).
    """
    best = (-1.0, near_yaw)
    for a in np.arange(near_yaw - max_dev, near_yaw + max_dev + step / 2,
                       step):
        c, s = math.cos(a), math.sin(a)
        u = xs * c + ys * s
        v = -xs * s + ys * c
        score = 0.0
        for w in (u, v):
            h = np.bincount(np.floor((w - w.min()) / resolution).astype(int))
            score += float(np.sum(h.astype(float) ** 2))
        if score > best[0]:
            best = (score, float(a))
    return best[1]


def wall_shift(w: np.ndarray, pitch: float) -> float:
    """
    Return the shift that puts the wall lines on cell boundaries.

    w are wall-point coordinates along one arena axis, relative to the
    start. Walls lie at phase + k * pitch (circular mean); boundaries should
    be at pitch / 2 + k * pitch. The result lies in [-pitch/2, pitch/2).
    """
    ang = np.arctan2(np.sum(np.sin(2 * math.pi * w / pitch)),
                     np.sum(np.cos(2 * math.pi * w / pitch)))
    phase = float(ang) * pitch / (2 * math.pi)
    return ((phase - pitch / 2 + pitch / 2) % pitch) - pitch / 2


def refine_arena_frame(occ_xy: np.ndarray, start: Transform2D,
                       p: RefineParams, resolution: float
                       ) -> Tuple[Transform2D, Dict[str, object]]:
    """
    Snap the start-pose arena frame to the walls seen around the start.

    occ_xy: (n, 2) occupied map points. Returns the refined map -> arena
    and what was done. Yaw snaps to the dominant wall direction if within
    max_yaw_rad of the start heading; then each axis shifts so walls lie on
    cell boundaries if the shift is within max_shift_m. Anything outside
    the limits, or too few points, leaves that part at the start pose.
    """
    info: Dict[str, object] = {'yaw_applied': False, 'shift_applied': False}
    if occ_xy.size == 0:
        info['reason'] = 'no wall points'
        return start, info
    d = np.hypot(occ_xy[:, 0] - start.x, occ_xy[:, 1] - start.y)
    pts = occ_xy[d <= p.radius_m]
    info['points'] = int(len(pts))
    if len(pts) < p.min_points:
        info['reason'] = f'only {len(pts)} wall points within {p.radius_m} m'
        return start, info
    xs, ys = pts[:, 0], pts[:, 1]
    # Search a little beyond the limit, so a correction at the limit is
    # recognised as such rather than clipped to it.
    found = dominant_wall_yaw(xs, ys, start.yaw, p.max_yaw_rad + math.radians(5),
                              p.yaw_step_rad, resolution)
    dyaw = math.atan2(math.sin(found - start.yaw), math.cos(found - start.yaw))
    info['yaw_correction_deg'] = math.degrees(dyaw)
    yaw = start.yaw
    if abs(dyaw) <= p.max_yaw_rad:
        yaw = found
        info['yaw_applied'] = True
    c, s = math.cos(yaw), math.sin(yaw)
    u = (xs - start.x) * c + (ys - start.y) * s
    v = -(xs - start.x) * s + (ys - start.y) * c
    du, dv = wall_shift(u, p.pitch), wall_shift(v, p.pitch)
    info['shift_m'] = (du, dv)
    if abs(du) <= p.max_shift_m and abs(dv) <= p.max_shift_m:
        info['shift_applied'] = True
    else:
        du = dv = 0.0
    return Transform2D(start.x + du * c - dv * s, start.y + du * s + dv * c,
                       math.atan2(math.sin(yaw), math.cos(yaw))), info
