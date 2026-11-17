"""
Exploration node (SPEC_MISSION_NAV.md section 5.2). P0 stub.

Subscribes to the map. Its interface to mission control depends on the
exploration method (O4) and is added in P3.
"""

from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import DOUBLE, STRING, declare_typed
from lite3_mission_nav_common.spin import run
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node


class ExplorationNode(Node):
    """Chooses the next exploration goal."""

    def __init__(self) -> None:
        super().__init__('exploration')
        self._params = declare_typed(self, {
            'map_topic': STRING,
            'min_frontier_size_m': DOUBLE,
            'cell_turn_rad': DOUBLE,
            'cell_reach_m': DOUBLE,
            'goal_timeout_s': DOUBLE,
        })
        self._map_sub = self.create_subscription(
            OccupancyGrid, self._params['map_topic'], self._on_map,
            contract_qos.LATCHED)
        self.get_logger().info('exploration stub started')

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.get_logger().debug(
            f'map {msg.info.width}x{msg.info.height}')


def main(args=None) -> None:
    """Run the exploration node."""
    run(ExplorationNode, args)


if __name__ == '__main__':
    main()
