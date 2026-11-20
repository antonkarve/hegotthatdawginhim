"""
Fit a side-camera mount by aligning lidar depth edges with image edges.

P2 task 7, used by tools/overlay.py --fit. ROS-free. A lidar point is a
depth edge when a neighbouring point, in direction from the sensor, is much
farther away: the near side of an object's outline. Projected through the
right mount, these points land on edges in the image. The score is the mean
of exp(-d / sigma) over the edge points, d being the pixel distance to the
nearest image edge, and a coordinate search maximises it.
"""

from dataclasses import dataclass
import itertools
import math
from typing import Callable, List, Optional, Sequence, Tuple

import cv2
import numpy as np
from scipy.spatial import cKDTree

from lite3_perception.core.extrinsics import OPTICAL_IN_MOUNT
from lite3_perception.core.projection import (
    apply, CameraModel, invert, rpy_matrix)

Triple = Tuple[float, float, float]


@dataclass(frozen=True)
class FitResult:
    """Best mount found and its score."""

    xyz: Triple
    rpy_deg: Triple
    score: float


def lidar_edges(points: np.ndarray, angle_rad: float = 0.012,
                min_jump_m: float = 0.25, min_range_m: float = 0.3,
                neighbours: int = 30) -> np.ndarray:
    """
    Return the depth-edge points of a cloud in its sensor frame (N x 3).

    A point is kept when one of its nearest neighbours by direction, within
    angle_rad, is at least min_jump_m farther from the sensor.
    """
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    rng = np.linalg.norm(pts, axis=1)
    keep = np.isfinite(rng) & (rng > min_range_m)
    pts, rng = pts[keep], rng[keep]
    if pts.shape[0] < 2:
        return np.zeros((0, 3))
    unit = pts / rng[:, None]
    k = min(neighbours + 1, pts.shape[0])
    # Chord length of the angle on the unit sphere.
    # Missing neighbours get index len(pts), which maps to range 0.
    _, idx = cKDTree(unit).query(
        unit, k=k, distance_upper_bound=2 * math.sin(angle_rad / 2))
    far = np.append(rng, 0.0)[idx].reshape(len(rng), -1)
    return pts[far.max(axis=1) - rng >= min_jump_m]


def edge_distance(image: np.ndarray, blur: int = 5, low: int = 40,
                  high: int = 120) -> np.ndarray:
    """Return each pixel's distance (px) to the nearest Canny edge."""
    gray = image if image.ndim == 2 else cv2.cvtColor(image,
                                                      cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(cv2.GaussianBlur(gray, (blur, blur), 0), low, high)
    return cv2.distanceTransform(255 - edges, cv2.DIST_L2, 3)


def optical_from_parent(xyz: Sequence[float],
                        rpy_deg: Sequence[float]) -> np.ndarray:
    """Return the parent -> optical-frame transform of a mount (4 x 4)."""
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(*(math.radians(a) for a in rpy_deg)) \
        @ OPTICAL_IN_MOUNT
    t[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return invert(t)


def alignment_score(model: CameraModel, t_optical_parent: np.ndarray,
                    frames: Sequence[Tuple[np.ndarray, np.ndarray]],
                    sigma_px: float = 3.0, min_depth_m: float = 0.2) -> float:
    """
    Mean over frames of the edge-alignment score, in [0, 1].

    frames: (edge points in the parent frame, edge_distance map). Edge points
    in front of the camera but projected outside the image count as misses,
    so a mount cannot score by pushing points out of view.
    """
    scores = []
    for pts, dist in frames:
        p = apply(t_optical_parent, pts)
        p = p[p[:, 2] > min_depth_m]
        if not p.shape[0]:
            scores.append(0.0)
            continue
        uv, ok = model.project(p)
        ok &= np.isfinite(uv).all(axis=1)
        h, w = dist.shape
        uv = uv[ok]
        inside = ((uv[:, 0] >= 0) & (uv[:, 0] <= w - 1)
                  & (uv[:, 1] >= 0) & (uv[:, 1] <= h - 1))
        px = np.round(uv[inside]).astype(int)
        d = dist[px[:, 1], px[:, 0]]
        scores.append(float(np.exp(-d / sigma_px).sum()) / p.shape[0])
    return float(np.mean(scores)) if scores else 0.0


def fit_mount(score: Callable[[Triple, Triple], float], xyz: Sequence[float],
              rpy_deg: Sequence[float],
              rot_steps_deg: Sequence[float] = (2.0, 1.0, 0.5, 0.25),
              trans_steps_m: Optional[Sequence[float]] = None,
              max_shift_m: float = 0.05) -> FitResult:
    """
    Coordinate search, coarse to fine, for the mount with the highest score.

    Rotation is always fitted. Translation is fitted only with trans_steps_m
    (one per rotation step), within max_shift_m of the start: at 1-3 m it is
    weakly constrained, so a tape measurement is usually better.
    """
    start = tuple(float(v) for v in xyz)
    cur_t: List[float] = list(start)
    cur_r: List[float] = [float(v) for v in rpy_deg]
    best = score(tuple(cur_t), tuple(cur_r))
    t_steps = trans_steps_m or [0.0] * len(rot_steps_deg)
    for step_r, step_t in zip(rot_steps_deg, t_steps):
        improved = True
        while improved:
            improved = False
            moves = [('r', i, s * step_r)
                     for i, s in itertools.product(range(3), (-1, 1))]
            if step_t:
                moves += [('t', i, s * step_t)
                          for i, s in itertools.product(range(3), (-1, 1))]
            for kind, i, delta in moves:
                t2, r2 = list(cur_t), list(cur_r)
                target = r2 if kind == 'r' else t2
                target[i] += delta
                if kind == 't' and abs(t2[i] - start[i]) > max_shift_m + 1e-9:
                    continue
                s2 = score(tuple(t2), tuple(r2))
                if s2 > best + 1e-6:
                    best, cur_t, cur_r, improved = s2, t2, r2, True
    return FitResult(tuple(cur_t), tuple(cur_r), best)
