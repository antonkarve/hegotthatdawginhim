"""
Mission control node (SPEC_MISSION_NAV.md section 5.1). P0 stub.

Starts PAUSED with the pause lock set, and creates every subscription and
client. Callbacks only log; nothing is acted on.
"""

from lite3_interfaces.msg import AttentionRequest, Hint, MissionState, Report
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import DOUBLE, STRING, declare_typed
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.action import CrossStairs, PushCurtain
from lite3_mission_nav_interfaces.srv import SetGait
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool

from lite3_mission.core.states import ContractState

PAUSE_QOS_DEPTH = 1


class MissionControlNode(Node):
    """Decision-maker of the mission_nav section."""

    def __init__(self) -> None:
        super().__init__('mission_control')
        self._params = declare_typed(self, {
            'mission_state_topic': STRING,
            'pause_topic': STRING,
            'hints_topic': STRING,
            'attention_topic': STRING,
            'reports_topic': STRING,
            'map_topic': STRING,
            'cross_stairs_action': STRING,
            'push_curtain_action': STRING,
            'set_gait_service': STRING,
            'pause_publish_rate_hz': DOUBLE,
            'detour_max_s': DOUBLE,
            'detour_budget_fraction': DOUBLE,
            'expected_run_s': DOUBLE,
            'curtain_hint_max_age_s': DOUBLE,
        })
        p = self._params
        if p['pause_publish_rate_hz'] <= 0.0:
            raise ValueError('pause_publish_rate_hz must be positive')

        self._state_pub = self.create_publisher(
            MissionState, p['mission_state_topic'],
            contract_qos.MISSION_STATE)
        self._pause_pub = self.create_publisher(
            Bool, p['pause_topic'], PAUSE_QOS_DEPTH)

        self._hints_sub = self.create_subscription(
            Hint, p['hints_topic'], self._on_hint, contract_qos.HINTS)
        self._attention_sub = self.create_subscription(
            AttentionRequest, p['attention_topic'], self._on_attention,
            contract_qos.ATTENTION)
        self._reports_sub = self.create_subscription(
            Report, p['reports_topic'], self._on_report,
            contract_qos.REPORTS)
        self._map_sub = self.create_subscription(
            OccupancyGrid, p['map_topic'], self._on_map,
            contract_qos.LATCHED)

        self._cross_stairs = ActionClient(
            self, CrossStairs, p['cross_stairs_action'])
        self._push_curtain = ActionClient(
            self, PushCurtain, p['push_curtain_action'])
        self._set_gait = self.create_client(SetGait, p['set_gait_service'])

        self._state = ContractState.PAUSED
        self._publish_state()
        self._pause_timer = self.create_timer(
            1.0 / p['pause_publish_rate_hz'], self._publish_pause)
        self._publish_pause()
        self.get_logger().info('mission_control stub started (PAUSED)')

    def _publish_state(self) -> None:
        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = int(self._state)
        self._state_pub.publish(msg)
        self.get_logger().info(f'mission state: {self._state.name}')

    def _publish_pause(self) -> None:
        self._pause_pub.publish(Bool(data=True))

    def _on_hint(self, msg: Hint) -> None:
        self.get_logger().debug(f'hint kind={msg.kind}')

    def _on_attention(self, msg: AttentionRequest) -> None:
        self.get_logger().debug(
            f'attention request id={msg.request_id} type={msg.type}')

    def _on_report(self, msg: Report) -> None:
        self.get_logger().debug(
            f'report task={msg.task_id} status={msg.status}')

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.get_logger().debug(
            f'map {msg.info.width}x{msg.info.height}')

    def destroy_node(self) -> None:
        """Destroy the action clients, then the node."""
        self._cross_stairs.destroy()
        self._push_curtain.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the mission control node."""
    run(MissionControlNode, args)


if __name__ == '__main__':
    main()
