"""
Locate one camera frame's detections with the lidar (spec 6.2, 8.3, 8.4, 9).

ROS-free. The node supplies the camera model, the transform from the camera's
optical frame to arena at the image stamp, and the accumulated lidar points
already in the optical frame; this module does the rest.
"""

from dataclasses import dataclass
import math
from typing import FrozenSet, List, Optional, Sequence, Tuple

import numpy as np

from lite3_perception.core.geometry import (
    Box, check_survivor, nearest_cluster, points_in_box, survivor_top_height)
from lite3_perception.core.projection import (
    apply, apply_ray, CameraModel, floor_hit, horizontal_distance)

Point3 = Tuple[float, float, float]


@dataclass(frozen=True)
class FusionParams:
    """Thresholds and per-class rules (perception.yaml, lidar_fusion)."""

    box_shrink: float
    cluster_tolerance_m: float
    min_cluster_points: int
    survivor_max_top_height_m: float
    height_check_classes: FrozenSet[str]
    floor_ray_classes: FrozenSet[str]
    floor_point_classes: FrozenSet[str]


@dataclass(frozen=True)
class Detection:
    """One 2D detection in source-image pixels."""

    class_name: str
    score: float
    box: Box


@dataclass(frozen=True)
class Located:
    """Result for one detection; positions are in arena."""

    detection: Detection
    has_position: bool
    position: Point3
    camera_position: Point3
    range_m: float
    top_height_m: float
    has_floor_position: bool
    floor_position: Point3
    valid: bool
    reject_reason: str


_ZERO = (0.0, 0.0, 0.0)


def _xyz(p: np.ndarray) -> Point3:
    return float(p[0]), float(p[1]), float(p[2])


def _floor_point(camera: CameraModel, t_arena_opt: np.ndarray,
                 box: Box) -> Optional[np.ndarray]:
    origin, direction = apply_ray(t_arena_opt, np.zeros(3),
                                  camera.pixel_ray(*box.bottom_centre()))
    return floor_hit(origin, direction)


def locate_frame(detections: Sequence[Detection], camera: CameraModel,
                 t_arena_opt: np.ndarray, points_opt: np.ndarray,
                 params: FusionParams) -> List[Located]:
    """
    Locate every detection of one camera frame.

    points_opt is the accumulated cloud in the camera's optical frame
    (N x 3); it is projected once for all detections.
    """
    camera_position = t_arena_opt[:3, 3]
    if detections and points_opt.shape[0]:
        uv, in_front = camera.project(points_opt)
    else:
        uv = np.zeros((0, 2))
        in_front = np.zeros(0, dtype=bool)
    return [_locate_one(d, camera, t_arena_opt, points_opt, uv, in_front,
                        camera_position, params) for d in detections]


def _locate_one(det: Detection, camera: CameraModel, t_arena_opt: np.ndarray,
                points_opt: np.ndarray, uv: np.ndarray, in_front: np.ndarray,
                camera_position: np.ndarray,
                params: FusionParams) -> Located:
    position: Optional[np.ndarray] = None
    floor: Optional[np.ndarray] = None
    if det.class_name in params.floor_ray_classes or \
            det.class_name in params.floor_point_classes:
        floor = _floor_point(camera, t_arena_opt, det.box)

    if det.class_name in params.floor_ray_classes:
        position = floor
    elif uv.shape[0]:
        mask = points_in_box(uv, in_front, det.box.shrunk(params.box_shrink))
        cluster = nearest_cluster(points_opt[mask], np.zeros(3),
                                  params.cluster_tolerance_m,
                                  params.min_cluster_points)
        if cluster is not None:
            position = apply(t_arena_opt, cluster.mean(axis=0)[None, :])[0]

    range_m = (horizontal_distance(camera_position, position)
               if position is not None else math.nan)
    top_height = math.nan
    valid, reason = True, ''
    if det.class_name in params.height_check_classes:
        origin, direction = apply_ray(t_arena_opt, np.zeros(3),
                                      camera.pixel_ray(*det.box.top_centre()))
        top_height = survivor_top_height(origin, direction, range_m)
        valid, reason = check_survivor(top_height,
                                       params.survivor_max_top_height_m)

    return Located(
        detection=det,
        has_position=position is not None,
        position=_xyz(position) if position is not None else _ZERO,
        camera_position=_xyz(camera_position),
        range_m=range_m,
        top_height_m=top_height,
        has_floor_position=floor is not None,
        floor_position=_xyz(floor) if floor is not None else _ZERO,
        valid=valid,
        reject_reason=reason,
    )
