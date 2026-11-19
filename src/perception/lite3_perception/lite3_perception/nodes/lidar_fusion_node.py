"""
Lidar fusion node (SPEC_PERCEPTION.md sections 6.2 and 9).

Gives each detection an arena position, camera position, range, survivor
top height and, for stairs and terrain, a floor point. Thin wrapper: the
geometry is in core/fusion.py. Detections and scans wait in short queues
until the TF for their stamp is there (at most tf_wait_s), so the executor
never blocks on TF.
"""

from collections import deque
import math
from typing import Deque, Dict, Optional, Tuple

from geometry_msgs.msg import Point
from lite3_perception_interfaces.msg import LocatedDetection, LocatedDetectionArray
import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from lite3_perception.core.cloud import CloudBuffer
from lite3_perception.core.fusion import Detection, FusionParams, locate_frame
from lite3_perception.core.geometry import Box
from lite3_perception.core.projection import (
    apply, CameraModel, CameraModelError, invert, make_transform)
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, declare_cameras, declare_typed, INTEGER, STRING, STRING_ARRAY)

QOS_DEPTH = 10
MAX_PENDING_DETECTIONS = 60
MAX_PENDING_CLOUDS = 20
TF_CACHE_S = 15.0


def _stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _matrix(tf) -> np.ndarray:
    t, q = tf.transform.translation, tf.transform.rotation
    return make_transform([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def _point(xyz) -> Point:
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


def cloud_xyz(msg: PointCloud2) -> np.ndarray:
    """Return the finite x, y, z of a PointCloud2 as float32, N x 3."""
    pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'),
                                   skip_nans=True)
    if len(pts) == 0:
        return np.zeros((0, 3), dtype=np.float32)
    return np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float32)


class LidarFusionNode(Node):
    """Give each detection an arena position, camera position, range and top height."""

    def __init__(self) -> None:
        super().__init__('lidar_fusion')
        p = declare_typed(self, {
            'detections_topic_prefix': STRING,
            'located_topic': STRING,
            'rejected_topic': STRING,
            'cloud_topic': STRING,
            'arena_frame': STRING,
            'fixed_frame': STRING,
            'cloud_accumulation_s': DOUBLE,
            'cloud_lookahead_s': DOUBLE,
            'cloud_max_age_s': DOUBLE,
            'tf_wait_s': DOUBLE,
            'process_period_s': DOUBLE,
            'box_shrink': DOUBLE,
            'cluster_tolerance_m': DOUBLE,
            'min_cluster_points': INTEGER,
            'survivor_max_top_height_m': DOUBLE,
            'height_check_classes': STRING_ARRAY,
            'floor_ray_classes': STRING_ARRAY,
            'floor_point_classes': STRING_ARRAY,
            'stats_log_period_s': DOUBLE,
        })
        self._p = p
        self._fusion = FusionParams(
            box_shrink=p['box_shrink'],
            cluster_tolerance_m=p['cluster_tolerance_m'],
            min_cluster_points=p['min_cluster_points'],
            survivor_max_top_height_m=p['survivor_max_top_height_m'],
            height_check_classes=frozenset(p['height_check_classes']),
            floor_ray_classes=frozenset(p['floor_ray_classes']),
            floor_point_classes=frozenset(p['floor_point_classes']),
        )
        self._cameras = declare_cameras(self)
        self._models: Dict[str, Optional[CameraModel]] = {
            c.name: None for c in self._cameras}
        self._model_errors: Dict[str, str] = {}

        self._tf = Buffer(cache_time=Duration(seconds=TF_CACHE_S))
        self._tf_listener = TransformListener(self._tf, self)
        self._clouds = CloudBuffer(max_age_s=p['cloud_max_age_s'])
        self._pending_clouds: Deque[Tuple[float, str, np.ndarray, float]] = \
            deque(maxlen=MAX_PENDING_CLOUDS)
        self._pending: Deque[Tuple[str, Detection2DArray, float]] = \
            deque(maxlen=MAX_PENDING_DETECTIONS)
        self._stats = dict(frames=0, detections=0, positioned=0, rejected=0,
                           no_arena_tf=0, no_cloud_tf=0, no_camera_info=0,
                           clouds_dropped=0)

        self._located_pub = self.create_publisher(
            LocatedDetectionArray, p['located_topic'], QOS_DEPTH)
        self._rejected_pub = self.create_publisher(
            LocatedDetectionArray, p['rejected_topic'], QOS_DEPTH)
        prefix = p['detections_topic_prefix']
        self._subs = []
        for cam in self._cameras:
            self._subs.append(self.create_subscription(
                Detection2DArray, f'{prefix}/{cam.name}',
                lambda msg, name=cam.name: self._on_detections(name, msg),
                QOS_DEPTH))
            self._subs.append(self.create_subscription(
                CameraInfo, cam.info_topic,
                lambda msg, name=cam.name: self._on_camera_info(name, msg),
                qos_profile_sensor_data))
        self._subs.append(self.create_subscription(
            PointCloud2, p['cloud_topic'], self._on_cloud,
            qos_profile_sensor_data))
        self.create_timer(p['process_period_s'], self._process)
        self.create_timer(p['stats_log_period_s'], self._log_stats)
        self.get_logger().info(
            f'lidar_fusion started: cloud {p["cloud_topic"]} in '
            f'{p["fixed_frame"]}, positions in {p["arena_frame"]}')

    # ------------------------------------------------------------ inputs

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_camera_info(self, name: str, msg: CameraInfo) -> None:
        try:
            model = CameraModel.from_camera_info(
                msg.width, msg.height, list(msg.k), list(msg.d),
                msg.distortion_model)
        except CameraModelError as e:
            if self._model_errors.get(name) != str(e):
                self.get_logger().warn(
                    f'{name} camera_info not usable ({e}); its detections '
                    'get no position')
                self._model_errors[name] = str(e)
            self._models[name] = None
            return
        if self._models[name] is None:
            self.get_logger().info(
                f'{name} camera model: {msg.width} x {msg.height}, '
                f'{model.distortion_model}')
        self._model_errors.pop(name, None)
        self._models[name] = model

    def _on_cloud(self, msg: PointCloud2) -> None:
        self._pending_clouds.append((_stamp(msg.header), msg.header.frame_id,
                                     cloud_xyz(msg), self._now()))
        self._add_clouds()

    def _on_detections(self, name: str, msg: Detection2DArray) -> None:
        self._pending.append((name, msg, self._now()))

    # ------------------------------------------------------------ processing

    def _lookup(self, target: str, source: str,
                stamp: float) -> Optional[np.ndarray]:
        t = Time(seconds=stamp)
        if not self._tf.can_transform(target, source, t):
            return None
        try:
            return _matrix(self._tf.lookup_transform(target, source, t))
        except TransformException:
            return None

    def _add_clouds(self) -> None:
        now = self._now()
        keep: Deque[Tuple[float, str, np.ndarray, float]] = deque(
            maxlen=MAX_PENDING_CLOUDS)
        for stamp, frame, points, arrived in self._pending_clouds:
            t_fixed_cloud = self._lookup(self._p['fixed_frame'], frame, stamp)
            if t_fixed_cloud is not None:
                self._clouds.add(stamp, apply(t_fixed_cloud, points))
            elif now - arrived <= self._p['tf_wait_s']:
                keep.append((stamp, frame, points, arrived))
            else:
                self._stats['clouds_dropped'] += 1
        self._pending_clouds = keep

    def _process(self) -> None:
        self._add_clouds()
        now = self._now()
        while self._pending:
            name, msg, arrived = self._pending[0]
            timed_out = now - arrived > self._p['tf_wait_s']
            if not self._try_locate(name, msg, final=timed_out):
                break
            self._pending.popleft()

    def _try_locate(self, name: str, msg: Detection2DArray,
                    final: bool) -> bool:
        """Locate and publish one frame; False to wait for more data."""
        stamp = _stamp(msg.header)
        optical = msg.header.frame_id
        model = self._models[name]
        t_arena_opt = self._lookup(self._p['arena_frame'], optical, stamp)
        t_fixed_opt = self._lookup(self._p['fixed_frame'], optical, stamp)
        cloud_ready = (self._clouds.newest_stamp()
                       >= stamp + self._p['cloud_lookahead_s'])
        if not final and (model is None or t_arena_opt is None
                          or t_fixed_opt is None or not cloud_ready):
            return False

        detections = [Detection(
            class_name=d.results[0].hypothesis.class_id if d.results else '',
            score=d.results[0].hypothesis.score if d.results else 0.0,
            box=Box(d.bbox.center.position.x, d.bbox.center.position.y,
                    d.bbox.size_x, d.bbox.size_y)) for d in msg.detections]
        self._stats['frames'] += 1
        self._stats['detections'] += len(detections)

        located = []
        if detections and (model is None or t_arena_opt is None):
            self._stats['no_camera_info' if model is None
                        else 'no_arena_tf'] += 1
        elif detections:
            if t_fixed_opt is None:
                self._stats['no_cloud_tf'] += 1
                points_opt = np.zeros((0, 3))
            else:
                cloud = self._clouds.window(
                    stamp, self._p['cloud_accumulation_s'],
                    self._p['cloud_lookahead_s'])
                points_opt = apply(invert(t_fixed_opt), cloud)
            located = locate_frame(detections, model, t_arena_opt,
                                   points_opt, self._fusion)
        self._publish(name, msg, detections, located)
        return True

    def _publish(self, name, msg, detections, located) -> None:
        out = LocatedDetectionArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._p['arena_frame']
        rejected = LocatedDetectionArray(header=out.header)
        for i, src in enumerate(msg.detections):
            ld = LocatedDetection()
            ld.header = out.header
            ld.camera = name
            ld.class_name = detections[i].class_name
            ld.score = float(detections[i].score)
            ld.bbox = src.bbox
            ld.top_height_m = math.nan
            ld.range_m = math.nan
            ld.valid = True
            if located:
                r = located[i]
                ld.has_position = r.has_position
                ld.position = _point(r.position)
                ld.camera_position = _point(r.camera_position)
                ld.range_m = float(r.range_m)
                ld.top_height_m = float(r.top_height_m)
                ld.has_floor_position = r.has_floor_position
                ld.floor_position = _point(r.floor_position)
                ld.valid = r.valid
                ld.reject_reason = r.reject_reason
            self._stats['positioned'] += int(ld.has_position)
            out.detections.append(ld)
            if not ld.valid:
                self._stats['rejected'] += 1
                rejected.detections.append(ld)
        self._located_pub.publish(out)
        if rejected.detections:
            self._rejected_pub.publish(rejected)

    def _log_stats(self) -> None:
        s = self._stats
        self.get_logger().info(
            'lidar_fusion: ' + ', '.join(f'{k} {v}' for k, v in s.items()))
        for k in s:
            s[k] = 0


def main(args=None) -> None:
    """Run the lidar fusion node."""
    run(LidarFusionNode, args)


if __name__ == '__main__':
    main()
