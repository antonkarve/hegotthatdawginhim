"""
Lidar points in a detection box, clustering and the survivor height check.

Spec sections 9.2 and 9.3. ROS-free; points are N x 3 numpy arrays.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from lite3_perception.core.projection import height_at_range

REJECT_TOP_TOO_HIGH = 'survivor top too high'


@dataclass(frozen=True)
class Box:
    """Axis-aligned box in pixels, centre and size (vision_msgs convention)."""

    cx: float
    cy: float
    w: float
    h: float

    def shrunk(self, shrink: float) -> 'Box':
        """Return the box with width and height scaled by (1 - shrink)."""
        f = max(0.0, 1.0 - shrink)
        return Box(self.cx, self.cy, self.w * f, self.h * f)

    def top_centre(self) -> Tuple[float, float]:
        """Pixel at the middle of the top edge."""
        return self.cx, self.cy - self.h / 2.0

    def bottom_centre(self) -> Tuple[float, float]:
        """Pixel at the middle of the bottom edge."""
        return self.cx, self.cy + self.h / 2.0


def points_in_box(uv: np.ndarray, valid: np.ndarray, box: Box) -> np.ndarray:
    """Boolean mask of projected points (uv N x 2, valid N) inside box."""
    half_w, half_h = box.w / 2.0, box.h / 2.0
    with np.errstate(invalid='ignore'):
        inside = ((np.abs(uv[:, 0] - box.cx) <= half_w)
                  & (np.abs(uv[:, 1] - box.cy) <= half_h))
    return inside & valid


def euclidean_clusters(points: np.ndarray, tolerance: float,
                       min_points: int) -> List[np.ndarray]:
    """
    Index arrays of the clusters with at least min_points points.

    Two points are in the same cluster if a chain of neighbours closer
    than tolerance joins them.
    """
    n = points.shape[0]
    if n == 0 or n < min_points:
        return []
    pairs = cKDTree(points).query_pairs(tolerance, output_type='ndarray')
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                       shape=(n, n)) if len(pairs) else coo_matrix((n, n))
    _, labels = connected_components(graph, directed=False)
    clusters = []
    for label in np.unique(labels):
        idx = np.flatnonzero(labels == label)
        if idx.size >= min_points:
            clusters.append(idx)
    return clusters


def nearest_cluster(points: np.ndarray, origin: np.ndarray, tolerance: float,
                    min_points: int) -> Optional[np.ndarray]:
    """
    Points of the cluster nearest to origin, or None.

    Nearness is the median distance of a cluster's points from origin, so a
    few stray points at the edge of a box do not pull a far cluster in.
    """
    clusters = euclidean_clusters(points, tolerance, min_points)
    if not clusters:
        return None
    dist = np.linalg.norm(points - np.asarray(origin), axis=1)
    best = min(clusters, key=lambda idx: float(np.median(dist[idx])))
    return points[best]


def survivor_top_height(top_origin: np.ndarray, top_direction: np.ndarray,
                        range_m: float) -> float:
    """
    Height above the floor of a box's top edge, at the target's range.

    Spec 9.3, steps 1-3: top_origin and top_direction are the top-centre
    pixel ray in arena (z = 0 is the floor). NaN if not computable.
    """
    if not math.isfinite(range_m) or range_m <= 0:
        return math.nan
    height = height_at_range(top_origin, top_direction, range_m)
    return math.nan if height is None else height


def check_survivor(top_height_m: float,
                   max_top_height_m: float) -> Tuple[bool, str]:
    """
    Return (valid, reject_reason) for a survivor's box-top height (spec 9.3).

    Only a measured height above the limit rejects. NaN (no range) is left
    valid: without a range the detection has no position and no cell.
    """
    if math.isfinite(top_height_m) and top_height_m > max_top_height_m:
        return False, REJECT_TOP_TOO_HIGH
    return True, ''
