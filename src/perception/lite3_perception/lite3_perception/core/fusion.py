"""
Locate one camera frame's detections with the lidar (spec 6.2, 8.3, 8.4, 9).

ROS-free. The node supplies the camera model, the transform from the camera's
optical frame to arena at the image stamp, the accumulated lidar points
already in the optical frame and, for the blind-zone fallback (spec 9.4),
a wall ray-cast on the map; this module does the rest.
"""

from dataclasses import dataclass
import math
from typing import Callable, FrozenSet, List, Optional, Sequence, Tuple

import numpy as np

from lite3_perception.core.geometry import (
    Box, check_survivor, nearest_cluster, points_in_box, REJECT_ABOVE_WALL,
    REJECT_SEEN_THROUGH, REJECT_TOP_CUT_OFF, survivor_top_height)
from lite3_perception.core.projection import (
    apply, apply_ray, CameraModel, floor_hit, height_at_range,
    horizontal_distance)

Point3 = Tuple[float, float, float]
# (x, y, yaw, max_range_m) in arena -> distance to the first wall on the
# map, math.inf if none within max_range_m, None if unknown.
WallRay = Callable[[float, float, float, float], Optional[float]]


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
    blind_zone_classes: FrozenSet[str] = frozenset()
    blind_zone_max_range_m: float = 0.0
    blind_zone_range_margin_m: float = 0.0
    blind_zone_wall_backoff_m: float = 0.0
    # A survivor box whose top is within this many pixels of the image top
    # is cut off, so its height is unknown (spec 9.3); 0 turns it off.
    survivor_top_edge_px: float = 0.0
    # A survivor placed on a lidar cluster whose box shows mostly points
    # farther away is seen through a gap past that cluster (a person
    # outside the arena between two panels, spec 9.3): fewer than
    # survivor_near_min_share of the box's points within
    # survivor_near_margin_m of its range rejects it, if the box has at
    # least survivor_near_min_points and the range is at least
    # survivor_near_min_range_m (the lidar sees little closer). 0: off.
    survivor_near_min_share: float = 0.0
    survivor_near_margin_m: float = 0.25
    survivor_near_min_points: int = 30
    survivor_near_min_range_m: float = 0.45
    # Prints hang on walls (0.55 m tall), so a print's box bottom is below
    # the wall top; a box whose bottom edge is higher than this at its
    # range shows something above or behind the wall (a head over a panel,
    # spec 9.3). 0: off.
    survivor_max_bottom_height_m: float = 0.0
    # Classes starting with this prefix (VLM scene boxes, the scene_boxes
    # experiment) get the seen-through check too: the nearest cluster of
    # a far prop's box is often a wall in front of it. '': off.
    scene_class_prefix: str = ''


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
    blind_zone: bool = False      # placed by the blind-zone fallback


_ZERO = (0.0, 0.0, 0.0)


def _xyz(p: np.ndarray) -> Point3:
    return float(p[0]), float(p[1]), float(p[2])


def _floor_point(camera: CameraModel, t_arena_opt: np.ndarray,
                 box: Box) -> Optional[np.ndarray]:
    origin, direction = apply_ray(t_arena_opt, np.zeros(3),
                                  camera.pixel_ray(*box.bottom_centre()))
    return floor_hit(origin, direction)


def _blind_zone(det: Detection, camera: CameraModel,
                t_arena_opt: np.ndarray, walls: WallRay,
                params: FusionParams) -> Optional[Tuple[np.ndarray, float]]:
    """
    Position and wall range of a low, close target the lidar cannot see.

    The box's bottom edge is at or above the floor, so the floor hit of
    its bottom-centre ray bounds the target's horizontal distance. Within
    blind_zone_max_range_m, the first map wall along the box-centre bearing
    inside that bound (plus a margin) is taken as the wall the target is
    on; the position is backed off from it towards the camera so the cell
    bias keeps it on the camera's side. None if any step fails.
    """
    floor = _floor_point(camera, t_arena_opt, det.box)
    if floor is None:
        return None
    origin = t_arena_opt[:3, 3]
    bound = horizontal_distance(origin, floor)
    if bound > params.blind_zone_max_range_m:
        return None
    o, d = apply_ray(t_arena_opt, np.zeros(3),
                     camera.pixel_ray(det.box.cx, det.box.cy))
    if math.hypot(d[0], d[1]) < 1e-9:
        return None
    yaw = math.atan2(d[1], d[0])
    wall = walls(float(o[0]), float(o[1]), yaw,
                 bound + params.blind_zone_range_margin_m)
    if wall is None or not math.isfinite(wall):
        return None
    r = max(wall - params.blind_zone_wall_backoff_m, 0.0)
    z = height_at_range(o, d, wall)
    position = np.array([o[0] + r * math.cos(yaw), o[1] + r * math.sin(yaw),
                         z if z is not None else 0.0])
    return position, wall


def locate_frame(detections: Sequence[Detection], camera: CameraModel,
                 t_arena_opt: np.ndarray, points_opt: np.ndarray,
                 params: FusionParams,
                 walls: Optional[WallRay] = None) -> List[Located]:
    """
    Locate every detection of one camera frame.

    points_opt is the accumulated cloud in the camera's optical frame
    (N x 3); it is projected once for all detections. walls, if given,
    enables the blind-zone fallback for blind_zone_classes.
    """
    camera_position = t_arena_opt[:3, 3]
    if detections and points_opt.shape[0]:
        uv, in_front = camera.project(points_opt)
    else:
        uv = np.zeros((0, 2))
        in_front = np.zeros(0, dtype=bool)
    return [_locate_one(d, camera, t_arena_opt, points_opt, uv, in_front,
                        camera_position, params, walls) for d in detections]


def _seen_through(box_points: np.ndarray, t_arena_opt: np.ndarray,
                  camera_position: np.ndarray, range_m: float,
                  params: FusionParams) -> bool:
    """Return True if most lidar points in the box lie well beyond range_m."""
    if params.survivor_near_min_share <= 0 or not math.isfinite(range_m) \
            or range_m < params.survivor_near_min_range_m \
            or box_points.shape[0] < params.survivor_near_min_points:
        return False
    pts = apply(t_arena_opt, box_points)
    dist = np.hypot(pts[:, 0] - camera_position[0],
                    pts[:, 1] - camera_position[1])
    near = float(np.mean(dist <= range_m + params.survivor_near_margin_m))
    return near < params.survivor_near_min_share


def _locate_one(det: Detection, camera: CameraModel, t_arena_opt: np.ndarray,
                points_opt: np.ndarray, uv: np.ndarray, in_front: np.ndarray,
                camera_position: np.ndarray, params: FusionParams,
                walls: Optional[WallRay] = None) -> Located:
    position: Optional[np.ndarray] = None
    floor: Optional[np.ndarray] = None
    box_points = np.zeros((0, 3))
    # Per-class rules use the part before the first ':', so a decoded QR
    # code ('qr:<text>') follows the rules of 'qr'.
    rule = det.class_name.split(':', 1)[0]
    if rule in params.floor_ray_classes or \
            rule in params.floor_point_classes:
        floor = _floor_point(camera, t_arena_opt, det.box)

    if rule in params.floor_ray_classes:
        position = floor
    elif uv.shape[0]:
        mask = points_in_box(uv, in_front, det.box.shrunk(params.box_shrink))
        box_points = points_opt[mask]
        cluster = nearest_cluster(box_points, np.zeros(3),
                                  params.cluster_tolerance_m,
                                  params.min_cluster_points)
        if cluster is not None:
            position = apply(t_arena_opt, cluster.mean(axis=0)[None, :])[0]

    blind = None
    if position is None and walls is not None and \
            rule in params.blind_zone_classes:
        blind = _blind_zone(det, camera, t_arena_opt, walls, params)
        if blind is not None:
            position = blind[0]

    range_m = (horizontal_distance(camera_position, position)
               if position is not None else math.nan)
    top_height = math.nan
    valid, reason = True, ''
    if rule in params.height_check_classes:
        origin, direction = apply_ray(t_arena_opt, np.zeros(3),
                                      camera.pixel_ray(*det.box.top_centre()))
        # A blind-zone target is on the wall: check its height there.
        top_height = survivor_top_height(
            origin, direction, blind[1] if blind is not None else range_m)
        valid, reason = check_survivor(top_height,
                                       params.survivor_max_top_height_m)
        # A box cut off by the image top measures only the visible part
        # (legs of a person standing close), so its height is unknown.
        if valid and det.box.top_centre()[1] < params.survivor_top_edge_px:
            valid, reason = False, REJECT_TOP_CUT_OFF
        if valid and params.survivor_max_bottom_height_m > 0 and \
                math.isfinite(range_m):
            b_origin, b_direction = apply_ray(
                t_arena_opt, np.zeros(3),
                camera.pixel_ray(*det.box.bottom_centre()))
            bottom = survivor_top_height(b_origin, b_direction,
                                         blind[1] if blind is not None
                                         else range_m)
            if math.isfinite(bottom) and \
                    bottom > params.survivor_max_bottom_height_m:
                valid, reason = False, REJECT_ABOVE_WALL
        if valid and blind is None and _seen_through(
                box_points, t_arena_opt, camera_position, range_m, params):
            valid, reason = False, REJECT_SEEN_THROUGH
    elif params.scene_class_prefix and \
            det.class_name.startswith(params.scene_class_prefix) and \
            _seen_through(box_points, t_arena_opt, camera_position, range_m,
                          params):
        valid, reason = False, REJECT_SEEN_THROUGH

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
        blind_zone=blind is not None,
    )
