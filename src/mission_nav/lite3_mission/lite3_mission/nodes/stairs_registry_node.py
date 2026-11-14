"""
Stairs registry node (SPEC_MISSION_NAV.md section 5.3). P0 stub.

Publishes an empty marker array and creates the keepout mask publisher. The
CostmapFilterInfo publisher is added in P4 (needs nav2_msgs).
"""

from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import DOUBLE, STRING, declare_typed
from lite3_mission_nav_common.spin import run
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray


class StairsRegistryNode(Node):
    """Stores confirmed stairs; publishes markers and the keepout mask."""

    def __init__(self) -> None:
        super().__init__('stairs_registry')
        self._params = declare_typed(self, {
            'markers_topic': STRING,
            'keepout_mask_topic': STRING,
            'map_frame': STRING,
            'keepout_margin_m': DOUBLE,
            'lineup_distance_m': DOUBLE,
        })
        p = self._params
        self._markers_pub = self.create_publisher(
            MarkerArray, p['markers_topic'], contract_qos.LATCHED)
        self._mask_pub = self.create_publisher(
            OccupancyGrid, p['keepout_mask_topic'], contract_qos.LATCHED)
        self._markers_pub.publish(MarkerArray())
        self.get_logger().info('stairs_registry stub started')


def main(args=None) -> None:
    """Run the stairs registry node."""
    run(StairsRegistryNode, args)


if __name__ == '__main__':
    main()
