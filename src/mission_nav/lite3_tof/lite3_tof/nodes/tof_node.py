"""
ToF node (SPEC_MISSION_NAV.md section 5.11). P0 stub.

Creates the distance image publisher. The serial reader is added in P4; the
port is not opened in P0.
"""

from lite3_mission_nav_common.ros_params import (
    DOUBLE, INTEGER, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class TofNode(Node):
    """Publishes 8 x 8 VL53L7CX distances as a 32FC1 image in metres."""

    def __init__(self) -> None:
        super().__init__('tof_node')
        self._params = declare_typed(self, {
            'tof_topic': STRING,
            'port': STRING,
            'baud': INTEGER,
            'frame_id': STRING,
            'reconnect_period_s': DOUBLE,
        })
        self._tof_pub = self.create_publisher(
            Image, self._params['tof_topic'], qos_profile_sensor_data)
        self.get_logger().info('tof_node stub started (serial not opened)')


def main(args=None) -> None:
    """Run the ToF node."""
    run(TofNode, args)


if __name__ == '__main__':
    main()
