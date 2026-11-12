"""
Reporter node (SPEC_PERCEPTION.md section 6.5). P0 stub.

Creates every publisher, subscription and the SceneQuery client. When
publish_fake_report is true it publishes one fake report and its marker, for
the P0 HUMAN gate only.
"""

from typing import Dict, List

from geometry_msgs.msg import Point
from lite3_interfaces.msg import AttentionRequest, Hint, MissionState, Report
from lite3_perception_interfaces.action import SceneQuery
from lite3_perception_interfaces.msg import LocatedDetectionArray, QrDecode
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from lite3_perception import contract_qos
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, STRING, declare_typed)

QOS_DEPTH = 10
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
        specs = {
            'located_topic': STRING,
            'qr_topic': STRING,
            'mission_state_topic': STRING,
            'reports_topic': STRING,
            'markers_topic': STRING,
            'hints_topic': STRING,
            'attention_topic': STRING,
            'scene_query_action': STRING,
            'map_frame': STRING,
            'mission_path': STRING,
            'publish_fake_report': BOOL,
            'fake_report_position': DOUBLE_ARRAY,
            'fake_report_label': STRING,
            'fake_report_confidence': DOUBLE,
            'marker_scale_m': DOUBLE,
            'marker_text_height_m': DOUBLE,
            'marker_text_offset_m': DOUBLE,
        }
        specs.update({p: DOUBLE_ARRAY for p in KIND_COLOUR_PARAMS.values()})
        self._params = declare_typed(self, specs)
        self._colours = {
            kind: self._colour(self._params[param])
            for kind, param in KIND_COLOUR_PARAMS.items()
        }
        self._mission_state = MissionState.STATE_UNKNOWN
        self._reports: Dict[int, Report] = {}

        p = self._params
        self._reports_pub = self.create_publisher(
            Report, p['reports_topic'], contract_qos.REPORTS)
        self._markers_pub = self.create_publisher(
            MarkerArray, p['markers_topic'], contract_qos.REPORT_MARKERS)
        self._hints_pub = self.create_publisher(
            Hint, p['hints_topic'], contract_qos.HINTS)
        self._attention_pub = self.create_publisher(
            AttentionRequest, p['attention_topic'], contract_qos.ATTENTION)

        self._located_sub = self.create_subscription(
            LocatedDetectionArray, p['located_topic'], self._on_located,
            QOS_DEPTH)
        self._qr_sub = self.create_subscription(
            QrDecode, p['qr_topic'], self._on_qr, QOS_DEPTH)
        self._state_sub = self.create_subscription(
            MissionState, p['mission_state_topic'], self._on_mission_state,
            contract_qos.MISSION_STATE)
        self._scene_query = ActionClient(
            self, SceneQuery, p['scene_query_action'])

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
        report.header.frame_id = p['map_frame']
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

    def _on_mission_state(self, msg: MissionState) -> None:
        self._mission_state = msg.state

    def destroy_node(self) -> None:
        """Destroy the action client, then the node."""
        self._scene_query.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the reporter node."""
    run(ReporterNode, args)


if __name__ == '__main__':
    main()
