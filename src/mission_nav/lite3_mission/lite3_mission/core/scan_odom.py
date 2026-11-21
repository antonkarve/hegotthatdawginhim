"""
Scan-matching correction of leg-odometry position. ROS-free.

In the AI gait, leg odometry reports false translation (history 2026-11-22:
metres per turn, 0.46 m/s RMS walking straight at 0.31 m/s) while its yaw,
from the IMU, stays good. This module keeps leg yaw and replaces position:
each 2D scan (base_footprint frame) is matched by point-to-point ICP, seeded
with the leg yaw change, to a keyframe scan, and the position is the
keyframe's plus the matched translation. A new keyframe starts once the
robot has moved keyframe_dist_m or turned keyframe_yaw_rad: matching every
scan to the previous one adds up small-step errors (seen in simulation with
2.5 cm range quantisation at 1 cm per scan). Between scans, the published
position is the leg position plus an offset reset at every scan, so leg
errors build up for one scan period only. A rejected match (too few points,
poor fit, an implausible step) advances by the leg translation instead and
starts a new keyframe.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

import numpy as np

try:
    from scipy.spatial import cKDTree
except ImportError:                     # numpy brute force instead
    cKDTree = None


@dataclass(frozen=True)
class ScanOdomParams:
    """ICP and acceptance limits."""

    max_iterations: int = 30
    trim_percentile: float = 85.0     # ignore the worst matches per pass
    max_residual_m: float = 0.05      # median match distance to accept
    min_points: int = 60              # valid scan points needed
    max_step_m: float = 0.3           # largest translation per scan
    max_points: int = 400             # subsample larger scans
    keyframe_dist_m: float = 0.10     # new keyframe after this translation
    keyframe_yaw_rad: float = 0.2     # or this rotation


def _nearest(dst: np.ndarray, p: np.ndarray):
    if cKDTree is not None:
        return cKDTree(dst).query(p)
    d2 = ((p[:, None, :] - dst[None, :, :]) ** 2).sum(axis=2)
    idx = d2.argmin(axis=1)
    return np.sqrt(d2[np.arange(len(p)), idx]), idx


def icp(src: np.ndarray, dst: np.ndarray, th0: float,
        p: ScanOdomParams) -> Tuple[float, float, float, float]:
    """Return (th, tx, ty, median residual) mapping src into dst."""
    th, t = th0, np.zeros(2)
    tree = cKDTree(dst) if cKDTree is not None else None
    dist = np.array([math.inf])
    for _ in range(p.max_iterations):
        c, s = math.cos(th), math.sin(th)
        q = src @ np.array([[c, s], [-s, c]]) + t
        dist, idx = tree.query(q) if tree is not None else _nearest(dst, q)
        k = dist <= np.percentile(dist, p.trim_percentile)
        a, b = q[k], dst[idx[k]]
        ma, mb = a.mean(0), b.mean(0)
        u, _, vt = np.linalg.svd((a - ma).T @ (b - mb))
        r = vt.T @ u.T
        if np.linalg.det(r) < 0:
            vt[1] *= -1
            r = vt.T @ u.T
        dth = math.atan2(r[1, 0], r[0, 0])
        dt = mb - ma @ r.T
        th += dth
        t = t @ r.T + dt
        if abs(dth) < 1e-5 and np.hypot(*dt) < 1e-4:
            break
    return th, float(t[0]), float(t[1]), float(np.median(dist))


def scan_points(ranges, angle_min: float, angle_increment: float,
                range_min: float, range_max: float) -> np.ndarray:
    """Return finite scan returns as (n, 2) points in the scan frame."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    k = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return np.column_stack([r[k] * np.cos(a[k]), r[k] * np.sin(a[k])])


class ScanOdometry:
    """Position from scan matching, heading from leg odometry."""

    def __init__(self, params: ScanOdomParams) -> None:
        """Start with no scan; the first scan anchors the position."""
        self._p = params
        self._kf: Optional[np.ndarray] = None       # keyframe points
        self._kf_pos = (0.0, 0.0)
        self._kf_yaw = 0.0
        self._pos: Optional[Tuple[float, float]] = None
        self._prev_leg = (0.0, 0.0)
        self.offset = (0.0, 0.0)        # corrected minus leg position
        self.accepted = 0
        self.rejected = 0
        self.keyframes = 0

    def _new_keyframe(self, pts: np.ndarray, yaw: float) -> None:
        if len(pts) >= self._p.min_points:
            self._kf = pts
            self._kf_pos = self._pos
            self._kf_yaw = yaw
            self.keyframes += 1
        else:
            self._kf = None

    def update(self, points: np.ndarray, leg_x: float, leg_y: float,
               leg_yaw: float) -> bool:
        """
        Add a scan with the leg pose at its stamp; return True if matched.

        Afterwards, position = leg position + offset until the next scan.
        """
        pts = points
        if len(pts) > self._p.max_points:
            pts = pts[np.linspace(0, len(pts) - 1, self._p.max_points)
                      .astype(int)]
        matched = False
        if self._pos is None:
            self._pos = (leg_x, leg_y)
            self._new_keyframe(pts, leg_yaw)
        else:
            result = None
            if self._kf is not None and len(pts) >= self._p.min_points:
                dyaw = math.atan2(math.sin(leg_yaw - self._kf_yaw),
                                  math.cos(leg_yaw - self._kf_yaw))
                _, tx, ty, res = icp(pts, self._kf, dyaw, self._p)
                if res <= self._p.max_residual_m and \
                        math.hypot(tx, ty) <= self._p.max_step_m:
                    result = (tx, ty, dyaw)
            if result is not None:
                tx, ty, dyaw = result
                c, s = math.cos(self._kf_yaw), math.sin(self._kf_yaw)
                self._pos = (self._kf_pos[0] + c * tx - s * ty,
                             self._kf_pos[1] + s * tx + c * ty)
                matched = True
                self.accepted += 1
                if math.hypot(tx, ty) >= self._p.keyframe_dist_m or \
                        abs(dyaw) >= self._p.keyframe_yaw_rad:
                    self._new_keyframe(pts, leg_yaw)
            else:
                self.rejected += 1
                self._pos = (self._pos[0] + leg_x - self._prev_leg[0],
                             self._pos[1] + leg_y - self._prev_leg[1])
                self._new_keyframe(pts, leg_yaw)
        self.offset = (self._pos[0] - leg_x, self._pos[1] - leg_y)
        self._prev_leg = (leg_x, leg_y)
        return matched
