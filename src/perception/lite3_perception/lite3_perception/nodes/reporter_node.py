"""
Reporter node (SPEC_PERCEPTION.md section 6.5). P0 stub.

Loads and validates competition.yaml (exits if it is invalid) and creates
every publisher and subscription; callbacks are no-ops. When
publish_fake_report is true it publishes one fake report and its marker, for
the P0 HUMAN gate only.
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
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from lite3_perception import contract_qos, internal_qos
from lite3_perception.camera_io import subscribe_image
from lite3_perception.nodes._competition import load_or_exit
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, INTEGER, STRING, declare_cameras,
    declare_typed)

FAKE_REPORT_ID = 1
FAKE_REPORT_EVIDENCE = 'P0 fake report'
MARKER_NS_SHAPE = 'reports'
MARKER_NS_TEXT = 'report_labels'

KIND_COLOUR_PARAMS = {
    Report.KIND_UNKNOWN: 'marker_colour_unknown',
    Report.KIND_ROOM: 'marker_colour_room',
    Report.KIND_SURVIVOR: 'marker_colour_survivor',
    Report.KIND_QR: 'marker_colour_qr',
    Report.KIND_HAZARD: 'marker_colour_hazard',
    Report.KIND_OBJECT: 'marker_colour_object',
}


class ReporterNode(Node):
    """Decision-maker of the perception section."""

    def __init__(self) -> None:
        super().__init__('reporter')
        specs = {name: STRING for name in (
            'located_topic', 'qr_topic', 'scene_requests_topic',
            'scene_results_topic', 'task_submissions_topic',
            'task_status_topic', 'mission_state_topic', 'imu_topic',
            'map_topic', 'reports_topic', 'markers_topic', 'hints_topic',
            'attention_topic', 'cell_map_topic', 'arena_frame', 'base_frame',
            'competition_path', 'mosaic_layout', 'fake_report_label',
            'fake_report_frame')}
        specs.update({name: DOUBLE for name in (
            'pose_rate_hz', 'query_centre_radius_m', 'frame_window_s',
            'wall_max_range_m', 'cell_margin_threshold_m', 'cell_bias_m',
            'corner_ambiguity_m', 'vlm_min_conf', 'w_course', 'w_cloud',
            'w_local_survivor', 'persist_window_s', 'min_viewpoint_change_m',
            'scene_min_score', 'overwrite_margin', 'hint_rate_hz',
            'curtain_hint_min_score', 'request_ttl_s', 'item_min_score',
            'submit_threshold', 'finishing_min_score',
            'fake_report_confidence', 'marker_scale_m',
            'marker_text_height_m', 'marker_text_offset_m')})
        specs.update({name: INTEGER for name in (
            'max_queries_per_cell', 'mosaic_max_width_px',
            'mosaic_max_height_px', 'persist_frames', 'qr_approach_after',
            'approach_priority', 'second_view_priority')})
        specs.update({name: BOOL for name in (
            'exclude_open_views', 'survivor_tasks_distinct_cells',
            'publish_fake_report')})
        specs['fake_report_position'] = DOUBLE_ARRAY
        specs.update({p: DOUBLE_ARRAY for p in KIND_COLOUR_PARAMS.values()})
        self._params = declare_typed(self, specs)
        self._cameras = declare_cameras(self)
        self._colours = {
            kind: self._colour(self._params[param])
            for kind, param in KIND_COLOUR_PARAMS.items()
        }
        self._mission_state = MissionState.STATE_UNKNOWN
        self._reports: Dict[int, Report] = {}

        p = self._params
        self._competition = load_or_exit(self, p['competition_path'])

        self._reports_pub = self.create_publisher(
            Report, p['reports_topic'], contract_qos.REPORTS)
        self._markers_pub = self.create_publisher(
            MarkerArray, p['markers_topic'], contract_qos.REPORT_MARKERS)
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

        self.get_logger().info('reporter stub started')
        if p['publish_fake_report']:
            self._publish_fake_report()

    @staticmethod
    def _colour(rgba: List[float]) -> ColorRGBA:
        if len(rgba) != 4:
            raise ValueError('marker colours must be [r, g, b, a]')
        return ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])

    def _publish_fake_report(self) -> None:
        p = self._params
        position = p['fake_report_position']
        if len(position) != 3:
            raise ValueError('fake_report_position must be [x, y, z]')
        report = Report()
        report.header.frame_id = p['fake_report_frame']
        report.header.stamp = self.get_clock().now().to_msg()
        report.kind = Report.KIND_SURVIVOR
        report.id = FAKE_REPORT_ID
        report.linked_id = 0
        report.label = p['fake_report_label']
        report.position = Point(x=position[0], y=position[1], z=position[2])
        report.confidence = p['fake_report_confidence']
        report.evidence = FAKE_REPORT_EVIDENCE
        self._publish_report(report)
        self.get_logger().warn(
            f'published fake report id={report.id} label={report.label}')

    def _publish_report(self, report: Report) -> None:
        self._reports[report.id] = report
        self._reports_pub.publish(report)
        self._markers_pub.publish(self._build_markers())

    def _build_markers(self) -> MarkerArray:
        """Full marker set: one shape and one text label per report."""
        p = self._params
        array = MarkerArray()
        for report in self._reports.values():
            colour = self._colours.get(
                report.kind, self._colours[Report.KIND_UNKNOWN])

            shape = Marker()
            shape.header = report.header
            shape.ns = MARKER_NS_SHAPE
            shape.id = report.id
            shape.type = Marker.SPHERE
            shape.action = Marker.ADD
            shape.pose.position = report.position
            shape.pose.orientation.w = 1.0
            shape.scale.x = shape.scale.y = shape.scale.z = p['marker_scale_m']
            shape.color = colour

            text = Marker()
            text.header = report.header
            text.ns = MARKER_NS_TEXT
            text.id = report.id
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position = Point(
                x=report.position.x, y=report.position.y,
                z=report.position.z + p['marker_text_offset_m'])
            text.pose.orientation.w = 1.0
            text.scale.z = p['marker_text_height_m']
            text.color = colour
            text.text = f'{report.id}: {report.label}'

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
