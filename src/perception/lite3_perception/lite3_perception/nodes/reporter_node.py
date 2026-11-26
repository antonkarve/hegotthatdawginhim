"""
Reporter node (SPEC_PERCEPTION.md sections 6.5, 10 and 11).

The decision-maker of the section. It holds the per-cell map
(core/cell_map.py) and every task (core/tasks.py):
  - the robot's pose from TF drives the cell-query trigger
    (core/cell_trigger.py); a query takes each camera's best frame near the
    query moment from a gated frame ring (lowest IMU rate, then sharpness),
    leaves out views that look through an opening (occupancy grid), and
    sends one mosaic per cell (SceneRequest);
  - every 1 / scene_box_rate_hz s each camera's best recent frame goes
    out as a SceneBoxRequest (10.9); the boxes come back placed by
    lidar_fusion and vote for the cell they are in; with scene_source
    'boxes' they decide the scenes, each scene type in one cell;
  - SceneResults, persistent valid survivor detections and QR decodes are
    votes; after each, the task book decides what to submit
    (TaskSubmission); TaskStatus updates the reports;
  - persistent stairs, terrain, slots, curtain and final-cell tape
    detections become hints;
    cells left with votes but no scene get SECOND_VIEW requests, and so
    does the side of a queried cell that a lost camera would have seen;
  - a camera whose detections stop for detections_timeout_s raises an
    alert, and another when they resume.
When publish_fake_report is true, one task is shown as a DRY_RUN result in
a fixed cell, for the P0 HUMAN gate only; nothing else changes it then.
"""

import math
import threading
import time
from collections import deque
from typing import Dict, List, Optional

import cv2
from geometry_msgs.msg import Point
from lite3_interfaces.msg import AttentionRequest, Hint, MissionState, Report
from lite3_perception_interfaces.msg import (
    LocatedDetectionArray, QrDecode, SceneBoxRequest, SceneRequest,
    SceneResult, TaskStatus, TaskSubmission)
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu
from std_msgs.msg import ColorRGBA, Header, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray

from lite3_perception import contract_qos, internal_qos
from lite3_perception.camera_io import subscribe_image
from lite3_perception.core import scene_boxes as sb
from lite3_perception.core.cell_map import CellMap, NONE_SCENE, Vote
from lite3_perception.core.cell_trigger import CellTrigger
from lite3_perception.core.cells import (
    ArenaConfigError, cell_centre, load_cell_pitch, point_target_cell, snap)
from lite3_perception.core.competition import Competition, TaskTarget
from lite3_perception.core.detection import RateGate
from lite3_perception.core.frames import (
    blind_point, choose_frame, fit, make_grid, mosaic, OccGrid, point_in_view,
    ray_cell_exit, RateRing, tilt_deg, view_is_open)
from lite3_perception.core.geometry import Box
from lite3_perception.core.pose_guard import LOST, PoseGuard
from lite3_perception.core.hints import (
    FeatureSighting, HintTracker, Requests, second_view_cells)
from lite3_perception.core.images import (
    decode_compressed, decode_raw, ImageDecodeError)
from lite3_perception.core.projection import make_transform
from lite3_perception.core.reporting_gate import GateChange, ReportingGate
from lite3_perception.core.target_queries import (
    choose_view, TargetBook, View)
from lite3_perception.core.tasks import Candidate, QrTally, TaskBook
from lite3_perception.core.tracking import Tracker
from lite3_perception.nodes._competition import load_or_exit
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, INTEGER, INTEGER_ARRAY, STRING, STRING_ARRAY,
    declare_cameras, declare_typed)

FAKE_REPORT_DETAIL = 'P0 fake report'
MARKER_NS_SHAPE = 'tasks'
MARKER_NS_TEXT = 'task_labels'
NO_QUERY_STATES = (MissionState.STATE_ON_STAIRS,
                   MissionState.STATE_ON_TERRAIN,
                   MissionState.STATE_PUSHING_CURTAIN)
HINT_KINDS = {'curtain': Hint.KIND_CURTAIN, 'stairs': Hint.KIND_STAIRS,
              'uneven_terrain': Hint.KIND_UNEVEN_TERRAIN,
              # Proposed contract kinds (PLAN_P8b task 1): None until
              # Hint.msg has them; such hints are logged, not published.
              'slots': getattr(Hint, 'KIND_SLOTS', None),
              'final_tape': getattr(Hint, 'KIND_FINAL_BOUNDARY', None)}
STATUS_NAMES = {
    Report.STATUS_NONE: 'none',
    Report.STATUS_PENDING: 'pending',
    Report.STATUS_ACCEPTED: 'accepted',
    Report.STATUS_REJECTED: 'rejected',
    Report.STATUS_FAILING: 'failing',
    Report.STATUS_INVALID: 'invalid',
    Report.STATUS_DRY_RUN: 'dry_run',
}
STATUS_COLOUR_PARAMS = {
    status: f'marker_colour_{name}' for status, name in STATUS_NAMES.items()}


def _stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _image(msg):
    if isinstance(msg, CompressedImage):
        return decode_compressed(bytes(msg.data))
    return decode_raw(bytes(msg.data), msg.width, msg.height, msg.step,
                      msg.encoding)


def _matrix(tf) -> np.ndarray:
    t, q = tf.transform.translation, tf.transform.rotation
    return make_transform([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


class ReporterNode(Node):
    """Decision-maker of the perception section."""

    def __init__(self, **kwargs) -> None:
        """Declare parameters, build the state, wire every topic."""
        super().__init__('reporter', **kwargs)
        specs = {name: STRING for name in (
            'located_topic', 'qr_topic', 'scene_requests_topic',
            'scene_results_topic', 'task_submissions_topic',
            'task_status_topic', 'mission_state_topic', 'imu_topic',
            'map_topic', 'reports_topic', 'markers_topic', 'alerts_topic',
            'hints_topic', 'attention_topic', 'cell_map_topic',
            'detections_topic_prefix', 'arena_frame', 'base_frame',
            'competition_path', 'arena_path', 'mosaic_layout',
            'fake_report_task_id', 'fake_report_scene_type', 'scene_source',
            'scene_box_requests_topic', 'scene_class_prefix',
            'qr_class_prefix', 'qr_code_class', 'tape_class',
            'finish_service', 'mission_start_topic', 'reporting_service',
            'reporting_topic', 'tilt_frame')}
        specs.update({name: DOUBLE for name in (
            'pose_rate_hz', 'query_centre_radius_m', 'query_min_inside_m',
            'query_retreat_m', 'frame_buffer_s', 'frame_buffer_hz',
            'frame_window_s', 'wall_max_range_m', 'wall_beyond_cell_m',
            'query_neighbour_radius_m', 'neighbour_wall_max_range_m',
            'view_tf_tolerance_s', 'cell_margin_threshold_m',
            'cell_bias_m', 'corner_ambiguity_m', 'vlm_min_conf', 'w_course',
            'w_local_survivor', 'persist_window_s', 'track_iou',
            'track_max_age_s', 'min_viewpoint_change_m', 'scene_min_score',
            'overwrite_margin', 'hint_rate_hz', 'curtain_hint_min_score',
            'terrain_hint_min_score', 'stairs_depth_bias_m',
            'slots_hint_min_score', 'tape_hint_min_score',
            'request_ttl_s', 'item_min_score', 'submit_threshold',
            'finishing_min_score', 'detections_timeout_s',
            'detections_startup_s', 'pose_max_speed_mps', 'pose_jump_min_m',
            'pose_hold_s', 'run_deadline_s', 'fake_report_score',
            'marker_scale_m', 'marker_text_height_m',
            'marker_text_offset_m', 'scene_box_rate_hz',
            'scene_box_max_range_m', 'w_box', 'box_view_sep_m',
            'qr_link_band_m', 'scene_box_max_tilt_deg', 'target_min_gap_s',
            'target_fov_frac', 'target_min_range_m', 'target_max_range_m',
            'target_prefer_other_margin')})
        specs.update({name: INTEGER for name in (
            'max_queries_per_cell', 'map_max_cells', 'scene_min_requests',
            'mosaic_max_width_px',
            'mosaic_max_height_px', 'mosaic_jpeg_quality', 'persist_frames',
            'hint_persist_frames', 'tape_hint_persist_frames',
            'qr_approach_after', 'approach_priority',
            'second_view_priority', 'blind_view_priority',
            'scene_box_max_width_px', 'scene_box_max_height_px',
            'scene_box_jpeg_quality', 'box_min_frames', 'box_min_views',
            'box_confirm_frames', 'target_max_per_cell')})
        specs.update({name: BOOL for name in (
            'exclude_open_views', 'survivor_tasks_distinct_cells',
            'provisional_submissions', 'publish_fake_report',
            'blind_view_requests', 'blind_view_until_scene',
            'report_before_start', 'start_on_mission_state',
            'target_queries')})
        specs['fake_report_cell'] = INTEGER_ARRAY
        specs['blind_view_cameras'] = STRING_ARRAY
        specs['stairs_hint_cameras'] = STRING_ARRAY
        specs['scene_box_cameras'] = STRING_ARRAY
        specs['qr_ignore_texts'] = STRING_ARRAY
        specs.update({p: DOUBLE_ARRAY for p in STATUS_COLOUR_PARAMS.values()})
        p = self._params = declare_typed(self, specs)
        self._cameras = {c.name: c for c in declare_cameras(self)}
        if set(p['blind_view_cameras']) - set(self._cameras):
            self.get_logger().fatal(
                f'blind_view_cameras has unknown cameras: '
                f'{p["blind_view_cameras"]}')
            raise SystemExit(1)
        if set(p['scene_box_cameras']) - set(self._cameras) or \
                p['scene_source'] not in ('cells', 'boxes'):
            self.get_logger().fatal(
                f'scene_box_cameras has unknown cameras '
                f'({p["scene_box_cameras"]}) or scene_source '
                f'{p["scene_source"]!r} is not cells or boxes')
            raise SystemExit(1)
        self._colours = {s: self._colour(p[n])
                         for s, n in STATUS_COLOUR_PARAMS.items()}
        self._competition: Competition = load_or_exit(
            self, p['competition_path'])
        self._pitch = self._load_cell_pitch(p['arena_path'])
        self._lock = threading.RLock()

        # Decision state.
        self._cmap = CellMap({'course': p['w_course']},
                             p['w_local_survivor'], p['vlm_min_conf'],
                             p['scene_min_score'], p['overwrite_margin'],
                             p['min_viewpoint_change_m'],
                             p['scene_min_requests'], p['scene_source'],
                             p['w_box'], p['box_min_frames'],
                             p['box_min_views'], p['box_view_sep_m'],
                             p['box_confirm_frames'])
        self._book = TaskBook(self._competition, p['item_min_score'],
                              p['submit_threshold'], p['overwrite_margin'],
                              p['finishing_min_score'],
                              p['survivor_tasks_distinct_cells'],
                              p['provisional_submissions'], self._pitch,
                              p['qr_link_band_m'])
        self._qr = QrTally(p['qr_ignore_texts'])
        self._last_link = None
        self._trigger = CellTrigger(
            self._pitch, p['query_centre_radius_m'], p['query_min_inside_m'],
            p['query_retreat_m'], p['max_queries_per_cell'],
            p['query_neighbour_radius_m'])
        self._hints = HintTracker(
            self._pitch, p['hint_persist_frames'], p['persist_window_s'],
            p['hint_rate_hz'], p['curtain_hint_min_score'],
            p['corner_ambiguity_m'], p['stairs_hint_cameras'],
            p['stairs_depth_bias_m'], p['terrain_hint_min_score'],
            slots_min_score=p['slots_hint_min_score'],
            tape_min_score=p['tape_hint_min_score'],
            tape_persist_frames=p['tape_hint_persist_frames'])
        self._requests = Requests(p['request_ttl_s'], p['approach_priority'],
                                  p['second_view_priority'],
                                  p['blind_view_priority'])
        self._blind_done = set()                  # (camera, cell) satisfied
        self._trackers = {n: Tracker(p['track_iou'], p['persist_frames'],
                                     p['persist_window_s'],
                                     p['track_max_age_s'])
                          for n in self._cameras}
        self._frames = RateRing(p['frame_buffer_s'])
        self._frame_gates = {n: RateGate(p['frame_buffer_hz'])
                             for n in self._cameras}
        self._imu = deque(maxlen=1000)
        self._states = deque(maxlen=200)          # (t, state)
        self._state = MissionState.STATE_UNKNOWN
        self._finishing_done = False
        self._run_started = False                 # GO, its fallback, or operator ON
        # Evidence is collected only after GO and while the operator has
        # not turned reporting off (10.10).
        self._gate = ReportingGate(p['report_before_start'])
        self._run_start_t: Optional[float] = None
        self._grid: Optional[OccGrid] = None
        self._robot = None                        # (t, x, y)
        self._pose_guard = PoseGuard(p['pose_max_speed_mps'],
                                     p['pose_jump_min_m'], p['pose_hold_s'])
        self._request_id = 0
        self._box_request_id = 0
        self._box_tilted = 0
        self._targets = TargetBook(p['target_max_per_cell'],
                                   p['target_min_gap_s'])
        self._target_tried: Dict[tuple, float] = {}
        self._box_sent: Dict[str, int] = {}       # camera -> last grid index
        self._info_size: Dict[str, tuple] = {}    # camera -> (w, h)
        self._last_detection: Dict[str, Optional[float]] = {
            n: None for n in self._cameras}
        self._lost = {n: False for n in self._cameras}
        self._started = time.monotonic()
        self._reports: Dict[str, Report] = {
            t.task_id: self._empty_report(t) for t in self._competition.tasks}
        self._fake = p['publish_fake_report']

        self._tf = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf, self)

        self._reports_pub = self.create_publisher(
            Report, p['reports_topic'], contract_qos.REPORTS)
        self._markers_pub = self.create_publisher(
            MarkerArray, p['markers_topic'], contract_qos.REPORT_MARKERS)
        self._alerts_pub = self.create_publisher(
            String, p['alerts_topic'], contract_qos.ALERTS)
        self._hints_pub = self.create_publisher(
            Hint, p['hints_topic'], contract_qos.HINTS)
        self._attention_pub = self.create_publisher(
            AttentionRequest, p['attention_topic'], contract_qos.ATTENTION)
        self._cell_map_pub = self.create_publisher(
            MarkerArray, p['cell_map_topic'], internal_qos.INTERNAL)
        self._scene_requests_pub = self.create_publisher(
            SceneRequest, p['scene_requests_topic'], internal_qos.INTERNAL)
        self._submissions_pub = self.create_publisher(
            TaskSubmission, p['task_submissions_topic'], internal_qos.TASKS)
        self._box_requests_pub = self.create_publisher(
            SceneBoxRequest, p['scene_box_requests_topic'],
            internal_qos.INTERNAL) if p['scene_box_requests_topic'] else None

        self.create_subscription(LocatedDetectionArray, p['located_topic'],
                                 self._on_located, internal_qos.INTERNAL)
        self.create_subscription(QrDecode, p['qr_topic'], self._on_qr,
                                 internal_qos.INTERNAL)
        self.create_subscription(SceneResult, p['scene_results_topic'],
                                 self._on_scene_result, internal_qos.INTERNAL)
        self.create_subscription(TaskStatus, p['task_status_topic'],
                                 self._on_task_status, internal_qos.TASKS)
        self.create_subscription(Imu, p['imu_topic'], self._on_imu,
                                 qos_profile_sensor_data)
        self.create_subscription(MissionState, p['mission_state_topic'],
                                 self._on_mission_state,
                                 contract_qos.MISSION_STATE)
        self.create_service(Trigger, p['finish_service'], self._on_finish)
        self._reporting_pub = self.create_publisher(
            String, p['reporting_topic'], contract_qos.MISSION_STATE)
        self.create_subscription(Header, p['mission_start_topic'],
                                 self._on_mission_start,
                                 contract_qos.MISSION_START)
        self.create_service(SetBool, p['reporting_service'],
                            self._on_set_reporting)
        if p['map_topic']:
            self.create_subscription(OccupancyGrid, p['map_topic'],
                                     self._on_map, internal_qos.MAP)
        prefix = p['detections_topic_prefix']
        for name in self._cameras:
            self.create_subscription(
                Detection2DArray, f'{prefix}/{name}',
                self._detections_callback(name), internal_qos.INTERNAL)
        self._image_subs = [subscribe_image(self, cam, self._image_callback(n))
                            for n, cam in self._cameras.items()]
        for n, cam in self._cameras.items():
            if cam.info_topic and n in p['scene_box_cameras']:
                self.create_subscription(
                    CameraInfo, cam.info_topic,
                    lambda m, n=n: self._info_size.__setitem__(
                        n, (m.width, m.height)), qos_profile_sensor_data)
        self._box_jobs = deque(maxlen=2 * len(self._cameras))
        self._box_cond = threading.Condition()
        self._box_stop = False
        if self._box_requests_pub is not None and p['scene_box_rate_hz'] > 0:
            self.create_timer(0.25, self._on_box_timer)
            threading.Thread(target=self._box_worker, daemon=True,
                             name='scene_box_requests').start()
        self.create_timer(1.0 / p['pose_rate_hz'], self._on_pose_timer)
        self.create_timer(1.0, self._on_watchdog)
        if p['hint_rate_hz'] > 0:
            self.create_timer(1.0 / p['hint_rate_hz'], self._on_hint_timer)
        self.create_timer(1.0, self._on_deadline_timer)

        if self._fake:
            self._apply_fake_report()
        self._publish_all()
        self._publish_reporting()
        self.get_logger().info(f'reporting: {self._gate.status()}')
        self.get_logger().info(
            f'reporter started: {len(self._reports)} tasks, cell pitch '
            f'{self._pitch} m, map {p["map_topic"] or "none"}')

    # Start-up helpers ----------------------------------------------------

    def _load_cell_pitch(self, path: str) -> float:
        try:
            pitch = load_cell_pitch(path)
        except ArenaConfigError as e:
            self.get_logger().fatal(f'invalid arena file: {e}')
            raise SystemExit(1) from e
        return pitch

    @staticmethod
    def _colour(rgba: List[float]) -> ColorRGBA:
        if len(rgba) != 4:
            raise ValueError('marker colours must be [r, g, b, a]')
        return ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])

    def _empty_report(self, task: TaskTarget) -> Report:
        report = Report()
        report.header.frame_id = self._params['arena_frame']
        report.header.stamp = self.get_clock().now().to_msg()
        report.task_id = task.task_id
        report.task_type = task.task_type
        report.status = Report.STATUS_NONE
        return report

    def _apply_fake_report(self) -> None:
        """Show one task as a DRY_RUN result in a fixed cell (P0 gate only)."""
        p = self._params
        task_id = p['fake_report_task_id']
        if task_id not in self._reports:
            raise ValueError(f'fake_report_task_id {task_id!r} is not a task '
                             'in competition.yaml')
        cell = p['fake_report_cell']
        if len(cell) != 2:
            raise ValueError('fake_report_cell must be [cell_x, cell_y]')
        task = next(t for t in self._competition.tasks
                    if t.task_id == task_id)
        x, y = cell_centre(cell[0], cell[1], self._pitch)
        report = self._reports[task_id]
        vocab = self._competition.vocab
        # Targets may be 'any' (booklet v6.4), so the shown scene is a
        # parameter and the label is shown only if it is a real label.
        scene = p['fake_report_scene_type']
        report.scene_type = scene if scene in vocab.scene_types else ''
        report.label = task.label if task.label in (
            vocab.object_labels + vocab.hazard_labels) else ''
        report.has_cell = True
        report.cell_x, report.cell_y = cell[0], cell[1]
        report.position = Point(x=x, y=y, z=0.0)
        report.score = p['fake_report_score']
        report.status = Report.STATUS_DRY_RUN
        report.detail = FAKE_REPORT_DETAIL
        self.get_logger().warn(
            f'fake report: {task_id} in cell ({cell[0]}, {cell[1]}), DRY_RUN')

    # Inputs --------------------------------------------------------------

    def _image_callback(self, camera: str):
        def cb(msg) -> None:
            stamp = _stamp(msg.header)
            if self._frame_gates[camera].offer(stamp):
                self._frames.put(camera, stamp, msg)
        return cb

    def _detections_callback(self, camera: str):
        def cb(msg) -> None:
            self._last_detection[camera] = time.monotonic()
        return cb

    def _on_imu(self, msg: Imu) -> None:
        w = msg.angular_velocity
        self._imu.append((_stamp(msg.header),
                          math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z)))

    def _on_map(self, msg: OccupancyGrid) -> None:
        o = msg.info.origin
        yaw = 2.0 * math.atan2(o.orientation.z, o.orientation.w)
        i = msg.info
        self._grid = make_grid(i.resolution, o.position.x, o.position.y, yaw,
                               i.width, i.height, msg.data,
                               self._params['map_max_cells'])
        self._map_frame = msg.header.frame_id
        if self._grid is None:
            self.get_logger().warn(
                f'map {i.width} x {i.height} over map_max_cells; open-view '
                'check off until a smaller map arrives',
                throttle_duration_sec=30.0)

    def _on_mission_state(self, msg: MissionState) -> None:
        t = self.get_clock().now().nanoseconds * 1e-9
        if msg.state != self._state:
            self.get_logger().info(f'mission state {msg.state} at {t:.2f}')
        self._state = msg.state
        self._states.append((t, msg.state))
        # Fallback for a lost mission start message: a state only an
        # autonomous run reaches. Not PAUSED (waiting for GO) or MANUAL
        # (the robot driven or carried by hand before GO).
        if self._params['start_on_mission_state'] and msg.state not in (
                MissionState.STATE_UNKNOWN, MissionState.STATE_PAUSED,
                MissionState.STATE_MANUAL):
            self._gate_changed(self._gate.on_start(
                t, f'mission state {msg.state}'))
        # LAUNCH_ALIGN counts as FINISHING (docs/SPEC.md 7.3): it can follow
        # MANUAL or PAUSED directly when the final cell was reached by hand.
        if msg.state == MissionState.STATE_FINISHING:
            self._final_submissions('FINISHING')
        elif msg.state == MissionState.STATE_LAUNCH_ALIGN:
            self._final_submissions('LAUNCH_ALIGN')

    def _on_mission_start(self, msg: Header) -> None:
        """Open the reporting gate at GO (the stamp is the start time)."""
        t = _stamp(msg)
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        self._gate_changed(self._gate.on_start(t, 'mission start (GO)'))

    def _on_set_reporting(self, req: SetBool.Request,
                          res: SetBool.Response) -> SetBool.Response:
        """Turn reporting on or off on the operator's request (10.10)."""
        now = self.get_clock().now().nanoseconds * 1e-9
        self._gate_changed(self._gate.set_operator(req.data, now))
        res.success = True
        res.message = f'reporting {self._gate.status()}'
        return res

    def _gate_changed(self, change: Optional[GateChange]) -> None:
        # The run clock (run_deadline_s) starts at GO, or when the operator
        # first turns reporting on for a run without GO.
        if self._gate.started or self._gate.first_open is not None:
            self._run_started = True
        if change is None:
            return
        if not change.open:
            # A pass begun before the stop would be queried with frames
            # from the carry.
            self._trigger.abandon()
        self._alert(f'reporter: reporting {change.status} ({change.reason})',
                    error=False)
        self._publish_reporting()

    def _publish_reporting(self) -> None:
        self._reporting_pub.publish(String(data=self._gate.status()))

    def _on_finish(self, _req: Trigger.Request,
                   res: Trigger.Response) -> Trigger.Response:
        """Make the final submissions on the operator's request (11.4)."""
        res.success = True
        if self._finishing_done:
            res.message = 'final submissions already made'
        else:
            self._final_submissions('operator finish')
            res.message = 'final submissions made'
        return res

    def _final_submissions(self, why: str) -> None:
        """Submit every remaining task once (11.4); later decisions too."""
        if self._finishing_done:
            return
        self._finishing_done = True
        self.get_logger().info(f'{why}: final submissions')
        self._decide(finishing=True)
        self._publish_cell_map()

    def _on_deadline_timer(self) -> None:
        # The run clock starts when the mission leaves UNKNOWN or PAUSED and
        # never resets (restarts keep the timer running). A zero clock is
        # sim time before the bag's first /clock: wait for a real one.
        deadline = self._params['run_deadline_s']
        if deadline <= 0 or not self._run_started or self._finishing_done:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return
        if self._run_start_t is None or now < self._run_start_t:
            self._run_start_t = now
            return
        if now - self._run_start_t >= deadline:
            self._final_submissions(f'run deadline ({deadline:g} s)')

    def _queries_allowed(self, frame_t: float) -> bool:
        """
        Return True if a query may go out now with frames from frame_t.

        Both the state at the frames' time (what they show) and the state
        now (spec 10.8: no cell queries while on stairs or terrain or
        pushing a curtain) must allow it.
        """
        return self._gate.allows(frame_t) and \
            self._state_at(frame_t) not in NO_QUERY_STATES and \
            self._state not in NO_QUERY_STATES

    def _state_at(self, t: float) -> int:
        state = MissionState.STATE_UNKNOWN
        for ts, s in self._states:
            if ts <= t:
                state = s
        return state if self._states else self._state

    def _on_located(self, msg: LocatedDetectionArray) -> None:
        dets = msg.detections
        if not dets or self._fake or not self._gate.allows(_stamp(msg.header)):
            return
        prefix = self._params['scene_class_prefix']
        if prefix and dets[0].class_name.startswith(prefix):
            self._on_scene_boxes(msg)
            return
        qr_prefix = self._params['qr_class_prefix']
        if qr_prefix and dets[0].class_name.startswith(qr_prefix):
            self._on_qr_located(msg)
            return
        camera = dets[0].camera
        tracker = self._trackers.get(camera)
        if tracker is None:
            return
        stamp = _stamp(msg.header)
        # The tape is a thin rotated box whose overlap across frames says
        # little; the hint tracker's own persistence per boundary applies.
        tape = self._params['tape_class']
        if any(d.class_name == tape for d in dets):
            self._on_tape(stamp, [d for d in dets if d.class_name == tape])
            dets = [d for d in dets if d.class_name != tape]
            if not dets:
                return
        boxes = [(d.class_name, Box(d.bbox.center.position.x,
                                    d.bbox.center.position.y,
                                    d.bbox.size_x, d.bbox.size_y))
                 for d in dets]
        p = self._params
        now = self.get_clock().now().nanoseconds * 1e-9
        changed = False
        trusted = self._pose_guard.trusted
        for d, a in zip(dets, tracker.update(stamp, boxes)):
            if not a.persistent or not trusted:
                continue
            cam = (d.camera_position.x, d.camera_position.y,
                   d.camera_position.z)
            if d.class_name == 'survivor':
                if not (d.valid and d.has_position):
                    continue
                pos = (d.position.x, d.position.y, d.position.z)
                cell = point_target_cell(pos, cam, self._pitch,
                                         p['cell_margin_threshold_m'],
                                         p['cell_bias_m'])
                current = self._trigger.current
                pass_id = current[1] if current else -1
                robot = (self._robot[1], self._robot[2]) if self._robot \
                    else (cam[0], cam[1])
                with self._lock:
                    changed |= self._cmap.add_local_survivor(cell, pass_id,
                                                             robot)
                self._target(cell, 'survivor', d.camera, stamp)
            elif d.class_name == p['qr_code_class']:
                if d.valid and d.has_position:
                    pos = (d.position.x, d.position.y, d.position.z)
                    cell = point_target_cell(
                        pos, cam, self._pitch,
                        p['cell_margin_threshold_m'], p['cell_bias_m'])
                    with self._lock:
                        self._qr.add_code(cell)
                    self._target(cell, 'qr', d.camera, stamp)
            elif d.class_name in HINT_KINDS:
                pos = (d.position.x, d.position.y, d.position.z) \
                    if d.has_position else None
                floor = (d.floor_position.x, d.floor_position.y, 0.0) \
                    if d.has_floor_position else None
                hint = self._hints.add(FeatureSighting(
                    stamp, d.class_name, d.score, pos, cam, floor,
                    d.camera), now)
                if hint is not None:
                    self._publish_hint(hint)
        if changed:
            self._decide()

    def _target(self, cell, kind: str, camera: str, stamp: float) -> None:
        """
        Query the scene of a survivor or QR cell from its best view (P9b).

        Owner's rule (2026-11-27): such a cell always holds a scene. The
        frame is the buffered one, of any camera, that best looks at the
        cell (core/target_queries.py); a persistent detection fires again
        on its next sighting if none qualifies now.
        """
        p = self._params
        cell = tuple(cell)
        if not p['target_queries'] or self._box_requests_pub is None or \
                self._finishing_done or not self._gate.open:
            return
        with self._lock:
            known = self._cmap.scene_known(cell) is not None
        if not self._targets.due(cell, stamp, known) or \
                stamp - self._target_tried.get(cell, -1e9) < 0.5:
            return
        self._target_tried[cell] = stamp
        views, msgs = [], {}
        for name, cam in self._cameras.items():
            for s, m in self._frames.around(name, stamp, p['frame_buffer_s']):
                if not self._level(s):
                    continue
                pose = self._arena_axis(name, s)
                if pose is None:
                    continue
                views.append(View(name, s, pose[0], pose[1], pose[3],
                                  cam.hfov_deg))
                msgs[(name, s)] = m
        best = choose_view(views, cell, self._pitch, camera,
                           p['target_fov_frac'], p['target_min_range_m'],
                           p['target_max_range_m'],
                           p['target_prefer_other_margin'])
        if best is None or not self._queries_allowed(best.stamp):
            return
        self._targets.sent(cell, stamp)
        self.get_logger().info(
            f'target cell {cell} ({kind}, seen by {camera}): {best.camera} '
            f'frame {best.stamp:.2f} (query {self._targets.count(cell)})')
        with self._box_cond:
            self._box_jobs.append((best.camera,
                                   [(best.stamp, msgs[(best.camera,
                                                       best.stamp)])],
                                   list(self._imu), 1))
            self._box_cond.notify()

    def _on_tape(self, stamp: float, dets) -> None:
        """Feed valid final-cell tape lines to the hint tracker (8.6)."""
        if not self._pose_guard.trusted:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        for d in dets:
            if not (d.valid and d.has_floor_position):
                continue
            floor = (d.floor_position.x, d.floor_position.y, 0.0)
            cam = (d.camera_position.x, d.camera_position.y,
                   d.camera_position.z)
            hint = self._hints.add(FeatureSighting(
                stamp, 'final_tape', d.score, floor, cam, floor, d.camera,
                float(d.floor_yaw)), now)
            if hint is not None:
                self._publish_hint(hint)

    def _on_hint_timer(self) -> None:
        """Republish sticky hints (the final-cell tape) out of view."""
        now = self.get_clock().now().nanoseconds * 1e-9
        for hint in self._hints.due(now):
            self._publish_hint(hint)

    def _on_qr_located(self, msg: LocatedDetectionArray) -> None:
        """Record where decoded QR codes are (11.2, the M03 link)."""
        if not self._pose_guard.trusted:
            return
        p = self._params
        placed = False
        for d in msg.detections:
            if not (d.valid and d.has_position):
                continue
            text = d.class_name[len(p['qr_class_prefix']):]
            pos = (d.position.x, d.position.y, d.position.z)
            cam = (d.camera_position.x, d.camera_position.y,
                   d.camera_position.z)
            cell = point_target_cell(pos, cam, self._pitch,
                                     p['cell_margin_threshold_m'],
                                     p['cell_bias_m'])
            with self._lock:
                before = self._qr.cell_of(text)
                self._qr.place(text, cell, (pos[0], pos[1]))
                after = self._qr.cell_of(text)
            if after != before:
                self.get_logger().info(
                    f'qr cell: {text!r} now in {after} ({d.camera}, placed '
                    f'at ({pos[0]:.2f}, {pos[1]:.2f}) in {cell})')
            placed = True
        if placed:
            self._decide()

    def _on_scene_boxes(self, msg: LocatedDetectionArray) -> None:
        """Count located scene boxes for the cell each is in (10.9)."""
        if not self._pose_guard.trusted:
            return
        p = self._params
        stamp = _stamp(msg.header)
        counted = False
        before = self._cmap.assignment()
        for d in msg.detections:
            parts = sb.split_class(d.class_name)
            if parts is None or not (d.valid and d.has_position):
                continue
            if p['scene_box_max_range_m'] > 0 and \
                    d.range_m > p['scene_box_max_range_m']:
                continue
            label, scene = parts
            pos = (d.position.x, d.position.y, d.position.z)
            cam = (d.camera_position.x, d.camera_position.y,
                   d.camera_position.z)
            cell = point_target_cell(pos, cam, self._pitch,
                                     p['cell_margin_threshold_m'],
                                     p['cell_bias_m'])
            with self._lock:
                counted |= self._cmap.add_box(
                    cell, (d.camera, stamp), scene, sb.vote_labels(label),
                    cam[:2])
        if counted:
            after = self._cmap.assignment()
            if after != before:
                self.get_logger().info('scene boxes: ' + ', '.join(
                    f'{c} {s} {self._cmap.boxes[c].scenes[s]}'
                    + ('' if self._cmap.resolved(c) else ' (leading)')
                    for c, s in sorted(after.items())))
                self._drop_blind_views()
            self._decide()
            self._publish_cell_map()

    def _on_box_timer(self) -> None:
        """
        Send each camera's best frame around each grid time (10.9).

        Grid times are whole multiples of 1 / scene_box_rate_hz in image
        time, taken once frames up to frame_window_s past them are in, so a
        replay of a bag asks about the same frames as the recording.
        """
        if self._fake or self._finishing_done or \
                not self._pose_guard.trusted or not self._gate.open:
            return
        p = self._params
        period = 1.0 / p['scene_box_rate_hz']
        half = min(p['frame_window_s'], period / 2.0)
        for name in p['scene_box_cameras']:
            newest = self._frames.newest(name)
            if newest is None:
                continue
            k = math.floor((newest - half) / period)
            last = self._box_sent.get(name)
            if last is not None and k <= last:
                continue
            self._box_sent[name] = k
            cands = self._frames.around(name, k * period, half)
            if cands:
                with self._box_cond:
                    self._box_jobs.append((name, cands, list(self._imu), 0))
                    self._box_cond.notify()

    def _box_worker(self) -> None:
        """Pick, decode and encode box frames off the executor (10.9)."""
        p = self._params
        while True:
            with self._box_cond:
                while not self._box_jobs and not self._box_stop:
                    self._box_cond.wait(0.5)
                if self._box_stop:
                    return
                name, cands, imu, priority = self._box_jobs.popleft()
            try:
                self._send_box_request(p, name, cands, imu, priority)
            except Exception as e:  # keep serving the other cameras
                self.get_logger().error(
                    f'scene box request {name}: {type(e).__name__}: {e}',
                    throttle_duration_sec=5.0)

    def _level(self, stamp: float) -> bool:
        """
        Whether the body is level enough at stamp for a box request.

        A tilted body points the cameras at the floor or over the walls
        (2026-11-26). The newest transform stands in for one not yet in
        (view_tf_tolerance_s); without any, the frame is kept.
        """
        p = self._params
        if p['scene_box_max_tilt_deg'] <= 0:
            return True
        try:
            q = self._lookup_near(p['tilt_frame'], p['base_frame'],
                                  stamp).transform.rotation
        except TransformException:
            return True
        return tilt_deg(q.x, q.y, q.z, q.w) <= p['scene_box_max_tilt_deg']

    def _send_box_request(self, p, name, cands, imu, priority=0) -> None:
        level = [c for c in cands if self._level(c[0])]
        if len(level) < len(cands):
            self._box_tilted += len(cands) - len(level)
            self.get_logger().info(
                f'scene box {name}: {len(cands) - len(level)} tilted frames '
                f'skipped ({self._box_tilted} in all)',
                throttle_duration_sec=10.0)
        best = choose_frame(level, imu, decode=lambda m: _image(m))
        if best is None or not self._queries_allowed(best[0]):
            return
        stamp, img_msg = best
        try:
            img = _image(img_msg)
        except ImageDecodeError:
            return
        w, h = self._info_size.get(name, (img.shape[1], img.shape[0]))
        small = fit(img, p['scene_box_max_width_px'],
                    p['scene_box_max_height_px'])
        self._box_request_id += 1
        req = SceneBoxRequest()
        req.header = img_msg.header
        req.request_id = self._box_request_id
        req.camera = name
        req.box_width, req.box_height = int(w), int(h)
        req.priority = priority
        req.image.header = img_msg.header
        req.image.format = 'jpeg'
        req.image.data = cv2.imencode(
            '.jpg', small, [cv2.IMWRITE_JPEG_QUALITY,
                            p['scene_box_jpeg_quality']])[1].tobytes()
        self._box_requests_pub.publish(req)

    def _on_qr(self, msg: QrDecode) -> None:
        if not msg.text or self._fake or \
                not self._gate.allows(_stamp(msg.header)):
            return
        with self._lock:
            self._qr.add(msg.text)
        self._decide()

    def _on_scene_result(self, msg: SceneResult) -> None:
        # The stamp is the query's frame time (scene_query copies it).
        if not msg.success or self._fake or \
                not self._gate.allows(_stamp(msg.header)):
            return
        vote = Vote(msg.scene_type, list(msg.object_labels),
                    list(msg.hazard_labels), msg.printed_person_visible,
                    msg.confidence, msg.qr_visible)
        with self._lock:
            counted = self._cmap.add_vlm((msg.cell_x, msg.cell_y),
                                         msg.backend, msg.request_id, vote)
        if counted:
            cell = (msg.cell_x, msg.cell_y)
            if self._cmap.resolved(cell) not in (None,):
                cancel = self._requests.satisfied('second_view', cell)
                if cancel is not None:
                    self._publish_request(cancel)
            self._drop_blind_views()
            self._decide()
            self._publish_cell_map()

    def _on_task_status(self, msg: TaskStatus) -> None:
        report = self._reports.get(msg.task_id)
        if report is None or self._fake:
            return
        report.status = msg.status
        report.detail = msg.detail
        report.header.stamp = self.get_clock().now().to_msg()
        self._publish_all()
        if msg.status in (Report.STATUS_REJECTED, Report.STATUS_INVALID):
            self.get_logger().error(f'{msg.task_id}: {msg.detail}')

    # Decisions -----------------------------------------------------------

    def _decide(self, finishing: bool = False) -> None:
        finishing = finishing or self._finishing_done
        with self._lock:
            subs = self._book.decide(self._cmap, self._qr, finishing)
            link = self._book.link
            for task in self._competition.tasks:
                cand = self._book.submitted.get(task.task_id) or \
                    self._book.candidate(self._cmap, self._qr, task.task_id)
                self._update_report(task.task_id, cand)
        if link != self._last_link:
            self.get_logger().info(
                f'qr link: {link[0]!r} -> survivor cell {link[1]}' if link
                else f'qr link lost (was {self._last_link})')
            self._last_link = link
        for c in subs:
            self._submit(c)
        if subs:
            self._publish_all()

    def _update_report(self, task_id: str, c: Optional[Candidate]) -> None:
        report = self._reports[task_id]
        if c is None:
            return
        report.scene_type = c.scene_type if c.scene_type != NONE_SCENE \
            else ''
        report.label = c.label
        report.message = c.message
        report.score = float(c.score)
        report.has_cell = c.cell is not None
        if c.cell is not None:
            report.cell_x, report.cell_y = c.cell
            x, y = c.pos(self._pitch)
            report.position = Point(x=x, y=y, z=0.0)

    def _submit(self, c: Candidate) -> None:
        msg = TaskSubmission()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.task_id = c.task_id
        msg.task_type = c.task_type
        msg.scene_type = c.scene_type
        msg.label = c.label
        pos = c.pos(self._pitch)
        msg.has_pos = pos is not None
        if pos is not None:
            msg.pos_x, msg.pos_y = pos
        msg.message = c.message
        msg.score = float(c.score)
        msg.provisional = not c.confirmed
        self._submissions_pub.publish(msg)
        report = self._reports[c.task_id]
        report.status = Report.STATUS_PENDING
        report.detail = ''
        self.get_logger().info(
            f'submit {c.task_id}: {c.scene_type} {c.label} {c.cell} '
            f'{c.message!r} score {c.score:g} '
            f'{"confirmed" if c.confirmed else "provisional"}')

    # Pose, queries, requests -----------------------------------------------

    def _on_pose_timer(self) -> None:
        if self._fake:
            return
        p = self._params
        try:
            tf = self._tf.lookup_transform(p['arena_frame'], p['base_frame'],
                                           Time())
        except TransformException:
            return
        t = _stamp(tf.header)
        x, y = tf.transform.translation.x, tf.transform.translation.y
        event = self._pose_guard.update(t, x, y)
        if event == LOST:
            self._trigger.abandon()
            step, speed = self._pose_guard.last_jump
            self._alert(f'reporter: pose jumped {step:.1f} m at {speed:.1f} '
                        'm/s (SLAM failure?); queries, votes and hints '
                        'paused')
        elif event is not None:
            self._alert(f'reporter: pose steady for '
                        f'{p["pose_hold_s"]:g} s; queries, votes and hints '
                        'resumed', error=False)
        if not self._pose_guard.trusted:
            self._robot = None
            return
        self._robot = (t, x, y)
        if not self._gate.open:
            self._requests.expire(self.get_clock().now().nanoseconds * 1e-9)
            return
        prev = self._trigger.current

        def resolved(c) -> bool:
            return self._cmap.resolved(c) is not None

        q = self._trigger.update(t, x, y, resolved=resolved,
                                 allowed=self._queries_allowed)
        if q is not None:
            self._query(q)
        for nq in self._trigger.update_neighbours(
                t, x, y, resolved=resolved, allowed=self._queries_allowed):
            self._query(nq)
        now = self.get_clock().now().nanoseconds * 1e-9
        current = self._trigger.current
        if prev is not None and (current is None or current[0] != prev[0]):
            self._left_cell(prev[0], snap((x, y), self._pitch), now)
        self._requests.expire(now)

    def _left_cell(self, cell, robot_cell, now: float) -> None:
        with self._lock:
            voted = [c for c in self._cmap.cells
                     if self._cmap.has_item_votes(c)]
            unresolved = [c for c in voted if self._cmap.resolved(c) is None]
        for c in second_view_cells(voted, unresolved, robot_cell):
            req = self._requests.ask('second_view', c, now,
                                     'votes but no resolved scene')
            if req is not None:
                self._publish_request(req)

    def _query(self, q) -> None:
        p = self._params
        views = []
        for name in self._cameras:
            cands = self._frames.around(name, q.t, p['frame_window_s'])
            best = choose_frame(cands, list(self._imu),
                                decode=lambda m: _image(m))
            if best is None:
                continue
            stamp, msg = best
            neighbour = q.reason == 'neighbour'
            if neighbour and not self._faces(name, stamp, q.cell):
                continue
            if p['exclude_open_views'] and self._view_open(
                    name, stamp, q.cell, neighbour):
                self.get_logger().info(
                    f'cell {q.cell}: {name} view open, left out')
                continue
            try:
                views.append((name, _image(msg)))
            except ImageDecodeError:
                continue
        if p['blind_view_requests'] and q.reason != 'neighbour':
            self._blind_views(q, [name for name, _ in views])
        tiles = mosaic(views, p['mosaic_layout'], p['mosaic_max_width_px'],
                       p['mosaic_max_height_px'])
        if not tiles:
            self.get_logger().info(f'cell {q.cell}: no view, not queried')
            if q.reason == 'neighbour':
                self._trigger.refund(q.cell)
            return
        for names, img in tiles:
            self._request_id += 1
            req = SceneRequest()
            req.header.stamp = Time(seconds=q.t).to_msg()
            req.header.frame_id = p['arena_frame']
            req.request_id = self._request_id
            req.cell_x, req.cell_y = q.cell
            req.cameras = names
            req.image.header = req.header
            req.image.format = 'jpeg'
            req.image.data = cv2.imencode(
                '.jpg', img, [cv2.IMWRITE_JPEG_QUALITY,
                              p['mosaic_jpeg_quality']])[1].tobytes()
            self._scene_requests_pub.publish(req)
            self.get_logger().info(
                f'query cell {q.cell} ({q.reason}, {q.distance_m:.2f} m, '
                f'frames {q.t:.2f}, now '
                f'{self.get_clock().now().nanoseconds * 1e-9:.2f}) '
                f'request {self._request_id}: {names}')

    def _lookup_near(self, target: str, source: str, stamp: float):
        """Transform at stamp, else the newest one if view_tf_tolerance_s old."""
        try:
            return self._tf.lookup_transform(target, source,
                                             Time(seconds=stamp))
        except TransformException:
            pass
        tf = self._tf.lookup_transform(target, source, Time())
        if stamp - _stamp(tf.header) > self._params['view_tf_tolerance_s']:
            raise TransformException(
                f'newest {target} <- {source} older than the frame')
        return tf

    def _blind_views(self, q, included: List[str]) -> None:
        """
        Ask for the side of the cell a lost camera would have seen (10.7).

        A lost camera in blind_view_cameras gets a SECOND_VIEW request for
        the queried cell, with the point where its optical axis leaves the
        cell; a view that looks out of the cell gets none (the next cell
        has its own query). A later query of the cell cancels the request
        once one of its views has the point within its HFOV, or the camera
        itself is back if the request has no point.
        """
        now = self.get_clock().now().nanoseconds * 1e-9
        cell = tuple(q.cell)
        for cam in self._params['blind_view_cameras']:
            kind = f'blind_view:{cam}'
            req = self._requests.live.get((kind, cell))
            if req is None or req.expires <= now:
                continue
            if self._covered(req, cam, included, q.t):
                cancel = self._requests.satisfied(kind, cell)
                self._blind_done.add((cam, cell))
                self._publish_request(cancel)
                self.get_logger().info(
                    f'cell {cell}: {cam} side seen, request '
                    f'{cancel.request_id} satisfied')
        if self._params['blind_view_until_scene']:
            with self._lock:
                known = self._cmap.scene_known(cell)
            if known:
                return
        for cam in self._params['blind_view_cameras']:
            if not self._lost.get(cam) or cam in included or \
                    (cam, cell) in self._blind_done:
                continue
            pose = self._arena_axis(cam, q.t)
            if pose is not None and self._view_open(cam, q.t, cell):
                continue
            point = None
            if pose is not None:
                x, y, z, yaw = pose
                point = blind_point(x, y, z, yaw, cell, self._pitch)
            req = self._requests.ask(
                f'blind_view:{cam}', cell, now,
                f'{cam} camera lost: view the {cam} side of the cell', point)
            if req is not None:
                self._publish_request(req)
                self.get_logger().info(
                    f'cell {cell}: {cam} camera lost, request '
                    f'{req.request_id} for point {point}')

    def _drop_blind_views(self) -> None:
        """Cancel live lost-camera requests of cells whose scene is known."""
        if not self._params['blind_view_until_scene']:
            return
        for kind, cell in list(self._requests.live):
            if not kind.startswith('blind_view:'):
                continue
            with self._lock:
                scene = self._cmap.scene_known(cell)
            if not scene:
                continue
            cancel = self._requests.satisfied(kind, cell)
            if cancel is None:
                continue
            self._blind_done.add((kind.split(':', 1)[1], cell))
            self._publish_request(cancel)
            self.get_logger().info(
                f'cell {cell}: scene {scene} known, request '
                f'{cancel.request_id} ({kind}) cancelled')

    def _covered(self, req, cam: str, included: List[str],
                 stamp: float) -> bool:
        if req.point is None:
            return cam in included
        for name in included:
            pose = self._arena_axis(name, stamp)
            if pose is None:
                continue
            x, y, _, yaw = pose
            if point_in_view(x, y, yaw, self._cameras[name].hfov_deg,
                             req.point[0], req.point[1]):
                return True
        return False

    def _arena_axis(self, camera: str, stamp: float):
        """Camera position and optical-axis yaw in arena, or None."""
        try:
            m = _matrix(self._lookup_near(
                self._params['arena_frame'],
                self._cameras[camera].optical_frame, stamp))
        except TransformException:
            return None
        axis = m[:3, 2]
        return (float(m[0, 3]), float(m[1, 3]), float(m[2, 3]),
                math.atan2(axis[1], axis[0]))

    def _faces(self, camera: str, stamp: float, cell) -> bool:
        """Return True if the cell's centre is within the camera's HFOV."""
        pose = self._arena_axis(camera, stamp)
        if pose is None:
            return False
        x, y, _, yaw = pose
        cx, cy = cell_centre(cell[0], cell[1], self._pitch)
        return point_in_view(x, y, yaw, self._cameras[camera].hfov_deg,
                             cx, cy)

    def _view_open(self, camera: str, stamp: float, cell,
                   neighbour: bool = False) -> bool:
        """
        Return True if the camera looks out of the queried cell (10.2).

        A view is closed only by a wall within the cell's own boundary
        along the optical axis (plus wall_beyond_cell_m), at most
        wall_max_range_m away (neighbour_wall_max_range_m for a neighbour
        query, whose camera is outside the cell); a prop in the next cell
        does not close it.
        """
        if self._grid is None:
            return False
        p = self._params
        frame = self._cameras[camera].optical_frame
        try:
            tf = self._lookup_near(self._map_frame, frame, stamp)
            arena = _matrix(self._lookup_near(p['arena_frame'], frame,
                                              stamp))
        except TransformException as e:
            self.get_logger().info(
                f'{camera} view check skipped (no transform near the frame '
                f'stamp: {type(e).__name__}); view kept')
            return False
        m = _matrix(tf)
        axis = m[:3, 2]                         # optical z: viewing direction
        yaw = math.atan2(axis[1], axis[0])
        a_axis = arena[:3, 2]
        exit_m = ray_cell_exit(arena[0, 3], arena[1, 3],
                               math.atan2(a_axis[1], a_axis[0]), cell,
                               self._pitch)
        cap = p['neighbour_wall_max_range_m'] if neighbour \
            else p['wall_max_range_m']
        reach = min(cap, exit_m + p['wall_beyond_cell_m'])
        open_ = view_is_open(self._grid, m[0, 3], m[1, 3], yaw, reach)
        return bool(open_)

    # Output ----------------------------------------------------------------

    def _publish_hint(self, h) -> None:
        msg = Hint()
        msg.header.frame_id = self._params['arena_frame']
        msg.header.stamp = Time(seconds=h.stamp).to_msg()
        kind = HINT_KINDS.get(h.kind)
        if kind is None:
            self.get_logger().info(
                f'{h.kind} hint {h.hint_id}: near {h.near} far {h.far} at '
                f'({h.position[0]:.2f}, {h.position[1]:.2f}), confidence '
                f'{h.confidence:.2f}; not published, Hint.msg has no kind '
                f'for it yet', throttle_duration_sec=2.0)
            return
        msg.hint_id = h.hint_id
        msg.kind = kind
        msg.near_cell_x, msg.near_cell_y = h.near
        msg.far_cell_x, msg.far_cell_y = h.far
        msg.position = Point(x=float(h.position[0]), y=float(h.position[1]),
                             z=0.0)
        msg.confidence = float(h.confidence)
        self._hints_pub.publish(msg)

    def _publish_request(self, r) -> None:
        msg = AttentionRequest()
        msg.header.frame_id = self._params['arena_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.request_id = r.request_id
        msg.type = (AttentionRequest.TYPE_APPROACH if r.kind == 'approach'
                    else AttentionRequest.TYPE_SECOND_VIEW)
        msg.cancel = r.cancel
        msg.has_target = True
        msg.cell_x, msg.cell_y = r.cell
        msg.has_point = r.point is not None
        if r.point is not None:
            msg.point = Point(x=r.point[0], y=r.point[1], z=r.point[2])
        msg.priority = r.priority
        msg.expires = Time(seconds=r.expires).to_msg()
        msg.reason = r.reason
        self._attention_pub.publish(msg)

    def _on_watchdog(self) -> None:
        now = time.monotonic()
        timeout = self._params['detections_timeout_s']
        startup = self._params['detections_startup_s']
        for name, last in self._last_detection.items():
            if last is None:
                # A camera that never sent anything is lost too.
                if not self._lost[name] and now - self._started > startup:
                    self._lost[name] = True
                    self._alert(f'reporter: no detections from {name} '
                                f'since start (> {startup:g} s)')
                continue
            lost = now - last > timeout
            if lost != self._lost[name]:
                self._lost[name] = lost
                text = (f'reporter: detections from {name} stopped '
                        f'(> {timeout:g} s)' if lost else
                        f'reporter: detections from {name} resumed')
                self._alert(text, error=lost)

    def _alert(self, text: str, error: bool = True) -> None:
        if error:
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)
        self._alerts_pub.publish(String(data=text))

    def _publish_all(self) -> None:
        for report in self._reports.values():
            self._reports_pub.publish(report)
        self._markers_pub.publish(self._build_markers())

    def _publish_cell_map(self) -> None:
        p = self._params
        array = MarkerArray()
        clear = Marker()
        clear.header.frame_id = p['arena_frame']
        clear.action = Marker.DELETEALL
        array.markers.append(clear)
        # From FINISHING on, the scenes the final submissions use (leading).
        with self._lock:
            cells = [(c, st, self._cmap.scene(c, self._finishing_done))
                     for c, st in self._cmap.cells.items()]
        for i, (cell, state, scene) in enumerate(sorted(
                cells, key=lambda x: x[0])):
            m = Marker()
            m.header.frame_id = p['arena_frame']
            m.ns = 'cells'
            m.id = i
            m.type = Marker.TEXT_VIEW_FACING
            m.action = Marker.ADD
            x, y = cell_centre(cell[0], cell[1], self._pitch)
            m.pose.position = Point(x=x, y=y, z=0.1)
            m.pose.orientation.w = 1.0
            m.scale.z = p['marker_text_height_m']
            m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            items = ', '.join(k for k, v in state.items.items() if v > 0)
            m.text = (f'{scene or "?"}'
                      + (f' [{items}]' if items else '')
                      + (f' S{state.survivor:g}' if state.survivor else ''))
            array.markers.append(m)
        self._cell_map_pub.publish(array)

    def _build_markers(self) -> MarkerArray:
        """Full marker set: clear, then a shape and a label per located task."""
        p = self._params
        array = MarkerArray()
        clear = Marker()
        clear.header.frame_id = p['arena_frame']
        clear.action = Marker.DELETEALL
        array.markers.append(clear)
        for index, task in enumerate(self._competition.tasks):
            report = self._reports[task.task_id]
            if not report.has_cell:
                continue
            colour = self._colours[report.status]
            shape = Marker()
            shape.header = report.header
            shape.ns = MARKER_NS_SHAPE
            shape.id = index
            shape.type = Marker.SPHERE
            shape.action = Marker.ADD
            shape.pose.position = report.position
            shape.pose.orientation.w = 1.0
            shape.scale.x = shape.scale.y = shape.scale.z = p['marker_scale_m']
            shape.color = colour
            text = Marker()
            text.header = report.header
            text.ns = MARKER_NS_TEXT
            text.id = index
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position = Point(
                x=report.position.x, y=report.position.y,
                z=report.position.z + p['marker_text_offset_m'])
            text.pose.orientation.w = 1.0
            text.scale.z = p['marker_text_height_m']
            text.color = colour
            text.text = f'{report.task_id}: {STATUS_NAMES[report.status]}'
            array.markers.extend([shape, text])
        return array

    def destroy_node(self) -> None:
        """Stop the scene box worker."""
        with self._box_cond:
            self._box_stop = True
            self._box_cond.notify_all()
        super().destroy_node()


def main(args=None) -> None:
    """Run the reporter node."""
    run(ReporterNode, args)


if __name__ == '__main__':
    main()
