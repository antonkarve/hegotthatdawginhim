"""
Reporter node (SPEC_PERCEPTION.md section 6.5). P0 stub.

Loads and validates competition.yaml and the shared arena.yaml (exits if
either is invalid), creates every publisher and subscription, and publishes
one Report per task with STATUS_NONE plus the matching marker set (section
11.5). Input callbacks are no-ops. When publish_fake_report is true, one task
is shown as a DRY_RUN result in a fixed cell, for the P0 HUMAN gate only.
"""

from typing import Dict, List

from geometry_msgs.msg import Point
from lite3_interfaces.msg import AttentionRequest, Hint, MissionState, Report
from lite3_perception_interfaces.msg import (
    LocatedDetectionArray, QrDecode, SceneRequest, SceneResult, TaskStatus,
    TaskSubmission)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from lite3_perception import contract_qos, internal_qos
from lite3_perception.camera_io import subscribe_image
from lite3_perception.core.cells import (
    ArenaConfigError, cell_centre, load_cell_pitch)
from lite3_perception.core.competition import Competition, TaskTarget
from lite3_perception.nodes._competition import load_or_exit
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, INTEGER, INTEGER_ARRAY, STRING,
    declare_cameras, declare_typed)

FAKE_REPORT_DETAIL = 'P0 fake report'
MARKER_NS_SHAPE = 'tasks'
MARKER_NS_TEXT = 'task_labels'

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


class ReporterNode(Node):
    """Decision-maker of the perception section."""

    def __init__(self) -> None:
        super().__init__('reporter')
        specs = {name: STRING for name in (
            'located_topic', 'qr_topic', 'scene_requests_topic',
            'scene_results_topic', 'task_submissions_topic',
            'task_status_topic', 'mission_state_topic', 'imu_topic',
            'map_topic', 'reports_topic', 'markers_topic', 'alerts_topic',
            'hints_topic', 'attention_topic', 'cell_map_topic',
            'arena_frame', 'base_frame', 'competition_path', 'arena_path',
            'mosaic_layout', 'fake_report_task_id')}
        specs.update({name: DOUBLE for name in (
            'pose_rate_hz', 'query_centre_radius_m', 'query_min_inside_m',
            'query_retreat_m', 'frame_buffer_s', 'frame_window_s',
            'wall_max_range_m', 'cell_margin_threshold_m', 'cell_bias_m',
            'corner_ambiguity_m', 'vlm_min_conf', 'w_course', 'w_cloud',
            'w_local_survivor', 'persist_window_s', 'min_viewpoint_change_m',
            'scene_min_score', 'overwrite_margin', 'hint_rate_hz',
            'curtain_hint_min_score', 'request_ttl_s', 'item_min_score',
            'submit_threshold', 'finishing_min_score', 'fake_report_score',
            'marker_scale_m', 'marker_text_height_m',
            'marker_text_offset_m')})
        specs.update({name: INTEGER for name in (
            'max_queries_per_cell', 'mosaic_max_width_px',
            'mosaic_max_height_px', 'persist_frames', 'qr_approach_after',
            'approach_priority', 'second_view_priority')})
        specs.update({name: BOOL for name in (
            'exclude_open_views', 'survivor_tasks_distinct_cells',
            'publish_fake_report')})
        specs['fake_report_cell'] = INTEGER_ARRAY
        specs.update({p: DOUBLE_ARRAY for p in STATUS_COLOUR_PARAMS.values()})
        self._params = declare_typed(self, specs)
        self._cameras = declare_cameras(self)
        self._colours = {
            status: self._colour(self._params[param])
            for status, param in STATUS_COLOUR_PARAMS.items()
        }
        self._mission_state = MissionState.STATE_UNKNOWN

        p = self._params
        self._competition: Competition = load_or_exit(
            self, p['competition_path'])
        self._cell_pitch = self._load_cell_pitch(p['arena_path'])
        self._reports: Dict[str, Report] = {
            task.task_id: self._empty_report(task)
            for task in self._competition.tasks
        }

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

        self._located_sub = self.create_subscription(
            LocatedDetectionArray, p['located_topic'], self._on_located,
            internal_qos.INTERNAL)
        self._qr_sub = self.create_subscription(
            QrDecode, p['qr_topic'], self._on_qr, internal_qos.INTERNAL)
        self._scene_results_sub = self.create_subscription(
            SceneResult, p['scene_results_topic'], self._on_scene_result,
            internal_qos.INTERNAL)
        self._task_status_sub = self.create_subscription(
            TaskStatus, p['task_status_topic'], self._on_task_status,
            internal_qos.TASKS)
        self._imu_sub = self.create_subscription(
            Imu, p['imu_topic'], self._on_imu, qos_profile_sensor_data)
        self._image_subs = [
            subscribe_image(self, cam, self._on_image)
            for cam in self._cameras
        ]
        self._state_sub = self.create_subscription(
            MissionState, p['mission_state_topic'], self._on_mission_state,
            contract_qos.MISSION_STATE)

        if p['publish_fake_report']:
            self._apply_fake_report()
        self._publish_all()
        self.get_logger().info('reporter stub started')

    def _load_cell_pitch(self, path: str) -> float:
        try:
            pitch = load_cell_pitch(path)
        except ArenaConfigError as e:
            self.get_logger().fatal(f'invalid arena file: {e}')
            raise SystemExit(1) from e
        self.get_logger().info(f'cell pitch {pitch} m')
        return pitch

    @staticmethod
    def _colour(rgba: List[float]) -> ColorRGBA:
        if len(rgba) != 4:
            raise ValueError('marker colours must be [r, g, b, a]')
        return ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])

    def _empty_report(self, task: TaskTarget) -> Report:
        """Report for a task with nothing found yet."""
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
            raise ValueError(
                f'fake_report_task_id {task_id!r} is not a task in '
                'competition.yaml')
        cell = p['fake_report_cell']
        if len(cell) != 2:
            raise ValueError('fake_report_cell must be [cell_x, cell_y]')
        task = next(t for t in self._competition.tasks if t.task_id == task_id)
        x, y = cell_centre(cell[0], cell[1], self._cell_pitch)

        report = self._reports[task_id]
        scenes = self._competition.vocab.scene_types
        report.scene_type = task.scene_type if task.scene_type in scenes else ''
        report.label = task.label or ''
        report.has_cell = True
        report.cell_x, report.cell_y = cell[0], cell[1]
        report.position = Point(x=x, y=y, z=0.0)
        report.score = p['fake_report_score']
        report.status = Report.STATUS_DRY_RUN
        report.detail = FAKE_REPORT_DETAIL
        self.get_logger().warn(
            f'fake report: {task_id} in cell ({cell[0]}, {cell[1]}), DRY_RUN')

    def _publish_all(self) -> None:
        for report in self._reports.values():
            self._reports_pub.publish(report)
        self._markers_pub.publish(self._build_markers())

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

    def _on_located(self, msg: LocatedDetectionArray) -> None:
        pass

    def _on_qr(self, msg: QrDecode) -> None:
        pass

    def _on_scene_result(self, msg: SceneResult) -> None:
        pass

    def _on_task_status(self, msg: TaskStatus) -> None:
        pass

    def _on_imu(self, msg: Imu) -> None:
        pass

    def _on_image(self, msg) -> None:
        pass

    def _on_mission_state(self, msg: MissionState) -> None:
        self._mission_state = msg.state


def main(args=None) -> None:
    """Run the reporter node."""
    run(ReporterNode, args)


if __name__ == '__main__':
    main()
