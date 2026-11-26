"""
ROS side of the dashboard: subscriptions only, spun in a background thread.

The node publishes nothing of its own (rosout logging is disabled; rclpy's
/parameter_events publisher cannot be removed and carries nothing we send).
"""

import threading
import time
from typing import Mapping, Optional

from lite3_interfaces.msg import (AttentionRequest, Hint, LaunchStatus, MissionState,
                                  Report)
from lite3_perception_interfaces.msg import (LocatedDetectionArray, QrDecode,
                                             SceneRequest, SceneResult, TaskStatus)
from nav_msgs.msg import OccupancyGrid, Path
from rcl_interfaces.msg import Log
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, Float64MultiArray, Header, Int32MultiArray, String
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from visualization_msgs.msg import MarkerArray

from .core.arena import (ArenaState, AttentionInfo, attention_expiry, cell_of,
                         HintInfo, Marker2D, yaw_from_quat)
from .core.media import CameraFeed, ScenesAndQr, Sighting, SurvivorLog, TopicStats
from .core.model import LaunchInfo, LOG_LEVELS, RunModel


def _qos(depth: int, latched: bool) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=(DurabilityPolicy.TRANSIENT_LOCAL if latched
                    else DurabilityPolicy.VOLATILE))


def _stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _time_s(t) -> float:
    return t.sec + t.nanosec * 1e-9


def _pose2(pose):
    q = pose.orientation
    return (pose.position.x, pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w))


def _rgba(c):
    return (c.r, c.g, c.b, c.a)


def _marker2d(m) -> Marker2D:
    return Marker2D(
        frame=m.header.frame_id, ns=m.ns, id=m.id, type=m.type, pose=_pose2(m.pose),
        scale=(m.scale.x, m.scale.y), color=_rgba(m.color),
        points=[(p.x, p.y) for p in m.points], colors=[_rgba(c) for c in m.colors],
        text=m.text)


# Size in bytes of the messages that matter for the link (images, maps).
SIZE_OF = {
    CompressedImage: lambda m: len(m.data),
    OccupancyGrid: lambda m: len(m.data),
    SceneRequest: lambda m: len(m.image.data),
}

# The camera view: newest frame only; a slow link drops frames, never queues.
LATEST_ONLY = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)

BEST_EFFORT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)

# The robot must never wait for the laptop (overnight plan D3, 2026-11-26):
# in run6 and run7 the dashboard's reliable /tf and /map readers over Wi-Fi
# are the likely reason odom_bridge's transform came 7 to 14 s late. The
# high-rate and large topics are read best effort, so the robot's writers
# never hold a sample for the laptop's acknowledgement.
TF_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.VOLATILE)
# /tf_static stays reliable and latched: sent once, a few hundred bytes,
# and best effort could lose it for good.
TF_STATIC_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                           reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
# The map: newest only, best effort and volatile; slam_toolbox publishes it
# about once a second (run4: 145 maps in 214 s). A best-effort reader does not
# get the latched last map (checked 2026-11-26 with test_bridge.py), so one
# reliable latched subscription fetches it at start and is then dropped.
MAP_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                     reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
ROSOUT_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                        reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)


class DashboardNode(Node):
    """Feeds the RunModel from the contract and perception topics."""

    def __init__(self, model: RunModel, topics: Mapping[str, str],
                 rosout_min_level: int = 30, arena: Optional[ArenaState] = None,
                 frames: Optional[Mapping[str, str]] = None,
                 tf_period_s: float = 0.2, feed: Optional[CameraFeed] = None,
                 scenes: Optional[ScenesAndQr] = None,
                 stats: Optional[TopicStats] = None,
                 camera_topic: str = '/perception/debug/{camera}/image/compressed',
                 camera_topics: Optional[Mapping[str, str]] = None,
                 survivors: Optional[SurvivorLog] = None) -> None:
        """Subscribe to the configured topics (contract QoS, docs/SPEC.md 7.1)."""
        super().__init__('lite3_dashboard', enable_rosout=False,
                         start_parameter_services=False)
        self._m = model
        self._a = arena
        self._stats = stats or TopicStats()
        self._feed = feed
        self._scenes = scenes
        self._survivors = survivors
        self._min_level = int(rosout_min_level)
        sub = self._sub
        sub(MissionState, topics['mission_state'], self._on_state, _qos(1, True))
        sub(Header, topics['mission_start'], self._on_start, _qos(1, True))
        sub(LaunchStatus, topics['launch_status'], self._on_launch, _qos(1, True))
        sub(Report, topics['reports'], self._on_report, _qos(20, True))
        sub(TaskStatus, topics['task_status'], self._on_task_status, _qos(20, True))
        sub(String, topics['alerts'], self._on_alert, _qos(20, True))
        if topics.get('reporting'):
            sub(String, topics['reporting'],
                lambda m: self._m.on_reporting(m.data, time.time()), _qos(1, True))
        sub(Log, topics['rosout'], self._on_rosout, ROSOUT_QOS)
        if arena is not None:
            self._init_arena(topics, frames or {}, tf_period_s)
        if scenes is not None:
            sub(SceneRequest, topics['scene_requests'], self._on_scene_request,
                _qos(10, False))
            sub(QrDecode, topics['qr'], self._on_qr, _qos(10, False))
        if arena is None and (scenes is not None or survivors is not None):
            sub(SceneResult, topics['scene_results'], self._on_scene_result,
                _qos(10, False))
        if arena is None and survivors is not None:
            sub(LocatedDetectionArray, topics['located'], self._on_located,
                _qos(10, False))
        if feed is not None:
            self._camera_topic = camera_topic
            # Cameras with their own topic (launch_seq's debug image).
            self._camera_topics = dict(camera_topics or {})
            self._camera_sub = None
            self._camera_name: Optional[str] = None
            self.create_timer(0.2, self._reconcile_camera)

    def _sub(self, msg_type, topic: str, callback, qos):
        """Subscribe, counting messages (and bytes, for images and maps)."""
        size = SIZE_OF.get(msg_type)
        stats = self._stats
        stats.register(topic)

        def wrapped(msg) -> None:
            stats.on_message(topic, time.time(), size(msg) if size else None)
            callback(msg)
        return self.create_subscription(msg_type, topic, wrapped, qos)

    # ----- stage 3: camera, scenes, QR

    def _reconcile_camera(self) -> None:
        """Hold exactly one camera subscription: the selected one, or none."""
        want = self._feed.camera
        if want == self._camera_name:
            return
        if self._camera_sub is not None:
            self.destroy_subscription(self._camera_sub)
            self._camera_sub = None
        self._camera_name = want
        if want:
            topic = self._camera_topics.get(want) or self._camera_topic.format(camera=want)
            self._camera_sub = self._sub(
                CompressedImage, topic,
                lambda m, cam=want: self._feed.on_frame(
                    cam, bytes(m.data), _stamp_s(m.header), time.time()),
                LATEST_ONLY)

    def _on_scene_request(self, msg: SceneRequest) -> None:
        self._scenes.on_request(msg.request_id, (msg.cell_x, msg.cell_y),
                                list(msg.cameras), bytes(msg.image.data), time.time())

    def _on_qr(self, msg: QrDecode) -> None:
        self._scenes.on_qr(msg.camera, msg.text, time.time())

    # ----- arena (stage 2)

    def _init_arena(self, topics: Mapping[str, str], frames: Mapping[str, str],
                    tf_period_s: float) -> None:
        self._arena_frame = frames.get('arena', 'arena')
        self._map_frame = frames.get('map', 'map')
        self._map_once = None
        self._map_once_done = False
        # base_footprint comes from mission_nav's odom_bridge; without it (a
        # perception-only session or bag replay) the robot's own base_link.
        self._robot_frames = [frames.get('robot', 'base_footprint')] + list(
            frames.get('robot_fallback', ['base_link']))
        # The listener only subscribes to /tf (best effort) and /tf_static.
        self._tf = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = TransformListener(
            self._tf, self, spin_thread=False, qos=TF_QOS,
            static_qos=TF_STATIC_QOS)
        sub = self._sub
        sub(OccupancyGrid, topics['map'], self._on_map, MAP_QOS)
        self._map_once = sub(OccupancyGrid, topics['map'], self._on_map_once,
                             _qos(1, True))
        sub(Path, topics['plan'], self._on_path, BEST_EFFORT)
        sub(Hint, topics['hints'], self._on_hint, _qos(10, False))
        sub(AttentionRequest, topics['attention'], self._on_attention, _qos(20, True))
        sub(Int32MultiArray, topics['stairs_cells'],
            lambda m: self._a.set_stairs_cells(m.data), _qos(1, True))
        sub(Int32MultiArray, topics['terrain_cells'],
            lambda m: self._a.set_terrain_cells(m.data), _qos(1, True))
        sub(Int32MultiArray, topics['curtain_sides'],
            lambda m: self._a.set_curtain_sides(m.data), _qos(1, True))
        sub(Float64MultiArray, topics['final_boundary'],
            lambda m: self._a.set_final_boundary(m.data), _qos(1, True))
        sub(Bool, topics['lidar_covered'],
            lambda m: self._a.set_lidar_covered(m.data), _qos(1, True))
        sub(MarkerArray, topics['exploration_markers'], self._on_markers, BEST_EFFORT)
        sub(MarkerArray, topics['cell_map'], self._on_cell_map, _qos(10, False))
        sub(SceneResult, topics['scene_results'], self._on_scene_result, _qos(10, False))
        sub(LocatedDetectionArray, topics['located'], self._on_located, _qos(10, False))
        self.create_timer(tf_period_s, self._on_tf_timer)

    def _lookup(self, frame: str):
        try:
            t = self._tf.lookup_transform(self._arena_frame, frame, Time())
        except TransformException:
            return None
        r = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_from_quat(r.x, r.y, r.z, r.w))

    def _on_tf_timer(self) -> None:
        now = time.time()
        if self._map_once_done and self._map_once is not None:
            self.destroy_subscription(self._map_once)
            self._map_once = None
        try:
            t = self._tf.lookup_transform(self._map_frame, self._arena_frame,
                                          Time())
            r = t.transform.rotation
            if self._a.on_arena_frame((t.transform.translation.x,
                                       t.transform.translation.y,
                                       yaw_from_quat(r.x, r.y, r.z, r.w))):
                if self._survivors is not None:
                    self._survivors.clear()
                self._m.on_alert(
                    'dashboard', 'WARN', 'new arena frame (the robot software '
                    'was started again): map, trail, hints and survivor cells '
                    'of the last run cleared', now)
        except TransformException:
            pass
        for frame in self._robot_frames:
            pose = self._lookup(frame)
            if pose is not None:
                self._a.set_robot(pose, now, frame)
                break
        for frame in self._a.frames_wanted():
            p = (0.0, 0.0, 0.0) if frame == self._arena_frame else self._lookup(frame)
            if p is not None:
                self._a.set_frame(frame, p)
        self._a.expire(now)

    def _on_map_once(self, msg: OccupancyGrid) -> None:
        """Take the latched map once; the subscription goes at the next tf tick."""
        if self._map_once is not None:
            self._on_map(msg)
            self._map_once_done = True

    def _on_map(self, msg: OccupancyGrid) -> None:
        i = msg.info
        self._a.set_map(msg.header.frame_id, i.width, i.height, i.resolution,
                        _pose2(i.origin), msg.data)
        self._m.on_activity(time.time())

    def _on_path(self, msg: Path) -> None:
        self._a.set_path(msg.header.frame_id,
                         [(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def _on_hint(self, msg: Hint) -> None:
        now = time.time()
        self._a.on_hint(HintInfo(
            hint_id=msg.hint_id, kind=msg.kind,
            near=(msg.near_cell_x, msg.near_cell_y), far=(msg.far_cell_x, msg.far_cell_y),
            position=(msg.position.x, msg.position.y), confidence=msg.confidence,
            received_at=now))
        self._m.on_activity(now)

    def _on_attention(self, msg: AttentionRequest) -> None:
        now = time.time()
        self._a.on_attention(AttentionInfo(
            request_id=msg.request_id, type=msg.type, priority=msg.priority,
            target=(msg.cell_x, msg.cell_y) if msg.has_target else None,
            point=(msg.point.x, msg.point.y) if msg.has_point else None,
            reason=msg.reason, received_at=now,
            expires_at=attention_expiry(now, _stamp_s(msg.header), _time_s(msg.expires))),
            cancel=msg.cancel)
        self._m.on_activity(now)

    def _on_markers(self, msg: MarkerArray) -> None:
        self._a.on_markers([_marker2d(m) for m in msg.markers],
                           [m.action for m in msg.markers])

    def _on_cell_map(self, msg: MarkerArray) -> None:
        self._a.on_markers([_marker2d(m) for m in msg.markers],
                           [m.action for m in msg.markers], cell_texts=True)

    def _on_scene_result(self, msg: SceneResult) -> None:
        result = {
            'backend': msg.backend, 'success': msg.success, 'error': msg.error,
            'scene_type': msg.scene_type, 'objects': list(msg.object_labels),
            'hazards': list(msg.hazard_labels), 'person': msg.printed_person_visible,
            'qr': msg.qr_visible, 'confidence': msg.confidence,
            'latency_s': msg.latency_s, 'request_id': msg.request_id,
            'evidence': msg.evidence, 'received_at': time.time()}
        if self._a is not None:
            self._a.on_scene_result((msg.cell_x, msg.cell_y), result)
        if self._scenes is not None:
            self._scenes.on_result(msg.request_id, result)
        if self._survivors is not None:
            self._survivors.on_scene((msg.cell_x, msg.cell_y), msg.success,
                                     msg.printed_person_visible, result['received_at'])

    def _on_located(self, msg: LocatedDetectionArray) -> None:
        pitch = self._a.pitch if self._a is not None else 1.02
        now = time.time()
        for d in msg.detections:
            cell = (cell_of(d.position.x, d.position.y, pitch) if d.has_position
                    else None)
            if self._survivors is not None:
                self._survivors.on_detection(Sighting(
                    received_at=now, camera=d.camera, class_name=d.class_name,
                    score=float(d.score), cell=cell,
                    xy=(d.position.x, d.position.y) if d.has_position else None,
                    range_m=float(d.range_m), valid=bool(d.valid),
                    reason=d.reject_reason))
            if cell is None or self._a is None:
                continue
            self._a.on_located(cell, {
                'camera': d.camera, 'class_name': d.class_name, 'score': d.score,
                'range_m': d.range_m, 'valid': d.valid, 'reason': d.reject_reason,
                'x': d.position.x, 'y': d.position.y})

    def _on_state(self, msg: MissionState) -> None:
        self._m.on_mission_state(msg.state, time.time())

    def _on_start(self, msg: Header) -> None:
        self._m.on_mission_start(_stamp_s(msg), time.time())

    def _on_launch(self, msg: LaunchStatus) -> None:
        self._m.on_launch_status(LaunchInfo(
            status=msg.status, error_px=msg.error_px, confidence=msg.confidence,
            reason=msg.reason), time.time())

    def _on_report(self, msg: Report) -> None:
        self._m.on_report(
            msg.task_id, time.time(), task_type=msg.task_type,
            scene_type=msg.scene_type, label=msg.label,
            cell=(msg.cell_x, msg.cell_y) if msg.has_cell else None,
            message=msg.message, score=float(msg.score), status=int(msg.status),
            detail=msg.detail)

    def _on_task_status(self, msg: TaskStatus) -> None:
        self._m.on_task_status(msg.task_id, msg.attempts, msg.payload_json, time.time())

    def _on_alert(self, msg: String) -> None:
        self._m.on_alert('perception/alerts', 'ALERT', msg.data, time.time())

    def _on_rosout(self, msg: Log) -> None:
        if msg.level < self._min_level:
            return
        level = LOG_LEVELS.get(msg.level, str(msg.level))
        self._m.on_alert(msg.name, level, msg.msg, time.time())


class RosThread:
    """Owns rclpy, the node and its executor thread."""

    def __init__(self, model: RunModel, topics: Mapping[str, str],
                 rosout_min_level: int = 30, arena: Optional[ArenaState] = None,
                 frames: Optional[Mapping[str, str]] = None,
                 tf_period_s: float = 0.2, **stage3) -> None:
        """Initialise rclpy and create the node; call start() to spin."""
        if not rclpy.ok():
            rclpy.init()
        self.node = DashboardNode(model, topics, rosout_min_level, arena, frames,
                                  tf_period_s, **stage3)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass

    def start(self) -> None:
        """Start spinning in the background."""
        self._thread.start()

    def stop(self) -> None:
        """Stop spinning and shut rclpy down."""
        self._executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self._thread.join(timeout=2.0)
