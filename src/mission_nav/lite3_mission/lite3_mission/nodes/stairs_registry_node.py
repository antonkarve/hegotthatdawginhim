"""
Stairs registry node (SPEC_MISSION_NAV.md section 5.3).

Publishes an empty marker array and the keepout mask that Nav2's
KeepoutFilter reads (through costmap_filter_info_server). Stairs confirmed by
perception are added in P4. Until then the mask is empty, or, in lab runs,
marks the configured cells (lab_keepout_cells, e.g. the stairs cell while
stairs are not tested) once the arena frame exists.
"""

from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER_ARRAY, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

from lite3_mission.core.cells import load_cell_pitch
from lite3_mission.core.grid import Transform2D
from lite3_mission.core.keepout import Mask, build_mask, cell_pairs
from lite3_mission.nodes.tf_util import lookup_2d


class StairsRegistryNode(Node):
    """Stores confirmed stairs; publishes markers and the keepout mask."""

    def __init__(self) -> None:
        super().__init__('stairs_registry')
        p = self._params = declare_typed(self, {
            'markers_topic': STRING,
            'keepout_mask_topic': STRING,
            'map_frame': STRING,
            'arena_frame': STRING,
            'arena_yaml_path': STRING,
            'keepout_margin_m': DOUBLE,
            'keepout_resolution_m': DOUBLE,
            'lineup_distance_m': DOUBLE,
            'lab_keepout_set': BOOL,
            'lab_keepout_cells': INTEGER_ARRAY,
            'arena_check_period_s': DOUBLE,
        })
        self._cells = cell_pairs(p['lab_keepout_cells']) \
            if p['lab_keepout_set'] else []
        self._markers_pub = self.create_publisher(
            MarkerArray, p['markers_topic'], contract_qos.LATCHED)
        self._mask_pub = self.create_publisher(
            OccupancyGrid, p['keepout_mask_topic'], contract_qos.LATCHED)
        self._markers_pub.publish(MarkerArray())
        # An empty mask at once, so the KeepoutFilter has one and stays quiet.
        self._publish(build_mask([], 1.0, 0.0, Transform2D(),
                                 p['keepout_resolution_m']))
        self._timer = None
        if self._cells:
            if not p['arena_yaml_path']:
                raise ValueError('arena_yaml_path is empty (set by the launch)')
            self._pitch = load_cell_pitch(p['arena_yaml_path'])
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._timer = self.create_timer(
                p['arena_check_period_s'], self._on_timer)
            self.get_logger().info(
                f'lab keepout cells {self._cells}: waiting for the arena frame')
        self.get_logger().info('stairs_registry started')

    def _on_timer(self) -> None:
        p = self._params
        tf = lookup_2d(self._tf_buffer, p['map_frame'], p['arena_frame'])
        if tf is None:
            return
        # map -> arena is static for the whole run: publish once.
        self._timer.cancel()
        mask = build_mask(self._cells, self._pitch, p['keepout_margin_m'],
                          tf, p['keepout_resolution_m'])
        self._publish(mask)
        self.get_logger().info(
            f'keepout mask published: cells {self._cells}, margin '
            f"{p['keepout_margin_m']} m, {mask.width} x {mask.height} px")

    def _publish(self, mask: Mask) -> None:
        msg = OccupancyGrid()
        msg.header.frame_id = self._params['map_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = mask.resolution
        msg.info.width = mask.width
        msg.info.height = mask.height
        msg.info.origin.position.x = mask.origin_x
        msg.info.origin.position.y = mask.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = mask.data
        self._mask_pub.publish(msg)


def main(args=None) -> None:
    """Run the stairs registry node."""
    run(StairsRegistryNode, args)


if __name__ == '__main__':
    main()
