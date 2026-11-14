"""
Curtain behaviour node (SPEC_MISSION_NAV.md section 5.10). P0 stub.

Aborts every goal with not_implemented. The velocity publisher exists but
never publishes in P0.
"""

from geometry_msgs.msg import Twist
from lite3_mission_nav_common.ros_params import DOUBLE, STRING, declare_typed
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.action import PushCurtain
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node

CMD_QOS_DEPTH = 1
NOT_IMPLEMENTED = 'not_implemented'


class CurtainBehaviourNode(Node):
    """Pushes straight through a curtain."""

    def __init__(self) -> None:
        super().__init__('curtain_behaviour')
        self._params = declare_typed(self, {
            'push_curtain_action': STRING,
            'cmd_vel_topic': STRING,
            'push_speed_mps': DOUBLE,
            'clear_distance_m': DOUBLE,
            'push_timeout_s': DOUBLE,
        })
        p = self._params
        self._cmd_pub = self.create_publisher(
            Twist, p['cmd_vel_topic'], CMD_QOS_DEPTH)
        self._server = ActionServer(
            self, PushCurtain, p['push_curtain_action'], self._execute)
        self.get_logger().info('curtain_behaviour stub started')

    def _execute(self, goal_handle: ServerGoalHandle) -> PushCurtain.Result:
        goal_handle.abort()
        self.get_logger().warn(f'push_curtain aborted: {NOT_IMPLEMENTED}')
        return PushCurtain.Result(success=False, error=NOT_IMPLEMENTED)

    def destroy_node(self) -> None:
        """Destroy the action server, then the node."""
        self._server.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the curtain behaviour node."""
    run(CurtainBehaviourNode, args)


if __name__ == '__main__':
    main()
