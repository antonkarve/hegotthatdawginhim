"""
Locomotion manager node (SPEC_MISSION_NAV.md section 5.8). P0 stub.

The only node that will command the Lite 3 (C1). In P0 it has no robot
output: it creates its subscriptions and answers every gait request with
not_implemented.
"""

from geometry_msgs.msg import Twist
from lite3_interfaces.msg import MissionState
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import DOUBLE, STRING, declare_typed
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.srv import SetGait
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu

CMD_QOS_DEPTH = 1
NOT_IMPLEMENTED = 'not_implemented'


class LocomotionManagerNode(Node):
    """Limits, watchdog, terrain check, gait and robot interface."""

    def __init__(self) -> None:
        super().__init__('locomotion_manager')
        self._params = declare_typed(self, {
            'cmd_vel_topic': STRING,
            'tof_topic': STRING,
            'imu_topic': STRING,
            'mission_state_topic': STRING,
            'set_gait_service': STRING,
            'max_linear_mps': DOUBLE,
            'max_angular_rps': DOUBLE,
            'terrain_max_speed_mps': DOUBLE,
            'watchdog_timeout_s': DOUBLE,
            'tof_stop_distance_m': DOUBLE,
        })
        p = self._params
        self._cmd_sub = self.create_subscription(
            Twist, p['cmd_vel_topic'], self._on_cmd, CMD_QOS_DEPTH)
        self._tof_sub = self.create_subscription(
            Image, p['tof_topic'], self._on_tof, qos_profile_sensor_data)
        # /imu/data type assumed sensor_msgs/Imu (UNVERIFIED, SPEC section 3).
        self._imu_sub = self.create_subscription(
            Imu, p['imu_topic'], self._on_imu, qos_profile_sensor_data)
        self._state_sub = self.create_subscription(
            MissionState, p['mission_state_topic'], self._on_state,
            contract_qos.MISSION_STATE)
        self._gait_srv = self.create_service(
            SetGait, p['set_gait_service'], self._on_set_gait)
        self.get_logger().info(
            'locomotion_manager stub started (no robot output)')

    def _on_cmd(self, msg: Twist) -> None:
        self.get_logger().debug(
            f'cmd lin={msg.linear.x:.2f} ang={msg.angular.z:.2f}')

    def _on_tof(self, msg: Image) -> None:
        self.get_logger().debug('tof frame')

    def _on_imu(self, msg: Imu) -> None:
        self.get_logger().debug('imu sample')

    def _on_state(self, msg: MissionState) -> None:
        self.get_logger().debug(f'mission state {msg.state}')

    def _on_set_gait(self, request: SetGait.Request,
                     response: SetGait.Response) -> SetGait.Response:
        response.success = False
        response.error = NOT_IMPLEMENTED
        self.get_logger().warn(
            f'set_gait {request.gait} refused: {NOT_IMPLEMENTED}')
        return response


def main(args=None) -> None:
    """Run the locomotion manager node."""
    run(LocomotionManagerNode, args)


if __name__ == '__main__':
    main()
