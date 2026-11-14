"""
Stairs behaviour node (SPEC_MISSION_NAV.md section 5.9). P0 stub.

Aborts every goal with not_implemented. The velocity publisher exists but
never publishes in P0.
"""

from geometry_msgs.msg import Twist
from lite3_mission_nav_common.ros_params import (
    DOUBLE, INTEGER, INTEGER_ARRAY, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.action import CrossStairs
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node

CMD_QOS_DEPTH = 1
NOT_IMPLEMENTED = 'not_implemented'


class StairsBehaviourNode(Node):
    """Crosses confirmed stairs with the stair gait."""

    def __init__(self) -> None:
        super().__init__('stairs_behaviour')
        self._params = declare_typed(self, {
            'cross_stairs_action': STRING,
            'cmd_vel_topic': STRING,
            'climb_speed_mps': DOUBLE,
            'max_heading_error_rad': DOUBLE,
            'crossing_timeout_s': DOUBLE,
            'exit_level_frames': INTEGER,
            'exit_max_pitch_rad': DOUBLE,
            'abort_max_pitch_rad': DOUBLE,
            'tof_lineup_left_columns': INTEGER_ARRAY,
            'tof_lineup_right_columns': INTEGER_ARRAY,
        })
        p = self._params
        self._cmd_pub = self.create_publisher(
            Twist, p['cmd_vel_topic'], CMD_QOS_DEPTH)
        self._server = ActionServer(
            self, CrossStairs, p['cross_stairs_action'], self._execute)
        self.get_logger().info('stairs_behaviour stub started')

    def _execute(self, goal_handle: ServerGoalHandle) -> CrossStairs.Result:
        goal_handle.abort()
        self.get_logger().warn(f'cross_stairs aborted: {NOT_IMPLEMENTED}')
        return CrossStairs.Result(success=False, error=NOT_IMPLEMENTED)

    def destroy_node(self) -> None:
        """Destroy the action server, then the node."""
        self._server.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the stairs behaviour node."""
    run(StairsBehaviourNode, args)


if __name__ == '__main__':
    main()
