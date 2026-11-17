"""
Locomotion manager node (SPEC_MISSION_NAV.md 5.8; PLAN_P2_MISSION_NAV.md).

The only node that commands the Lite 3 (C1). Takes the twist_mux output,
applies limits, the watchdog and the ToF stop check (C5), and streams the
result to the robot's /cmd_vel. Serves set_gait: gait switches only from a
stop (C4), and only allow-listed motion-host codes are sent (C6). Robot
output is off unless robot_output_enabled is set (P2-D1); with it off, no
publisher to the robot exists.
"""

import math
from typing import List, Optional

from geometry_msgs.msg import Twist
from lite3_interfaces.msg import MissionState
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, INTEGER_ARRAY, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.srv import SetGait
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from transfer_interfaces.msg import MotionSimpleCMD

from lite3_locomotion.core.gait import allowed, gait_code
from lite3_locomotion.core.limits import (
    clamp, Limits, StoppedDetector, tof_blocked, Velocity, Watchdog, ZERO)

CMD_QOS_DEPTH = 1
ROBOT_QOS_DEPTH = 1
GAIT_QOS_DEPTH = 10
ERR_NOT_STOPPED = 'not_stopped'
ERR_OUTPUT_DISABLED = 'output_disabled'
ERR_CODE_NOT_ALLOWED = 'code_not_allowed'


class LocomotionManagerNode(Node):
    """Limits, watchdog, ToF check, gait requests and robot output."""

    def __init__(self) -> None:
        super().__init__('locomotion_manager')
        self._params = declare_typed(self, {
            'cmd_vel_topic': STRING,
            'tof_topic': STRING,
            'imu_topic': STRING,
            'odom_topic': STRING,
            'mission_state_topic': STRING,
            'set_gait_service': STRING,
            'robot_cmd_topic': STRING,
            'gait_cmd_topic': STRING,
            'robot_output_enabled': BOOL,
            'output_rate_hz': DOUBLE,
            'max_linear_mps': DOUBLE,
            'max_lateral_mps': DOUBLE,
            'max_angular_rps': DOUBLE,
            'terrain_max_speed_mps': DOUBLE,
            'watchdog_timeout_s': DOUBLE,
            'cmd_zero_tolerance': DOUBLE,
            'stopped_speed_mps': DOUBLE,
            'stopped_hold_s': DOUBLE,
            'normal_gait_code': INTEGER,
            'terrain_gait_code': INTEGER,
            'allowed_codes': INTEGER_ARRAY,
            'send_moving_mode': BOOL,
            'moving_mode_code': INTEGER,
            'heartbeat_enabled': BOOL,
            'heartbeat_rate_hz': DOUBLE,
            'heartbeat_code': INTEGER,
            'tof_stop_enabled': BOOL,
            'tof_stop_distance_m': DOUBLE,
            'tof_max_age_s': DOUBLE,
            'tof_rows': INTEGER_ARRAY,
        })
        p = self._params
        if p['output_rate_hz'] <= 0.0 or p['heartbeat_rate_hz'] <= 0.0:
            raise ValueError('output_rate_hz and heartbeat_rate_hz must be > 0')
        self._limits = Limits(p['max_linear_mps'], p['max_lateral_mps'],
                              p['max_angular_rps'],
                              p['terrain_max_speed_mps'])
        self._watchdog = Watchdog(p['watchdog_timeout_s'])
        self._stopped = StoppedDetector(p['stopped_speed_mps'],
                                        p['stopped_hold_s'])
        self._allow = list(p['allowed_codes'])
        self._cmd: Velocity = ZERO
        self._on_terrain = False
        self._tof: Optional[List[List[float]]] = None
        self._tof_time: Optional[float] = None

        self._cmd_sub = self.create_subscription(
            Twist, p['cmd_vel_topic'], self._on_cmd, CMD_QOS_DEPTH)
        self._tof_sub = self.create_subscription(
            Image, p['tof_topic'], self._on_tof, qos_profile_sensor_data)
        self._imu_sub = self.create_subscription(
            Imu, p['imu_topic'], self._on_imu, qos_profile_sensor_data)
        self._odom_sub = self.create_subscription(
            Odometry, p['odom_topic'], self._on_odom, qos_profile_sensor_data)
        self._state_sub = self.create_subscription(
            MissionState, p['mission_state_topic'], self._on_state,
            contract_qos.MISSION_STATE)
        self._gait_srv = self.create_service(
            SetGait, p['set_gait_service'], self._on_set_gait)

        self._robot_pub = None
        self._gait_pub = None
        if p['robot_output_enabled']:
            self._robot_pub = self.create_publisher(
                Twist, p['robot_cmd_topic'], ROBOT_QOS_DEPTH)
            self._gait_pub = self.create_publisher(
                MotionSimpleCMD, p['gait_cmd_topic'], GAIT_QOS_DEPTH)
            self._output_timer = self.create_timer(
                1.0 / p['output_rate_hz'], self._publish_output)
            if p['heartbeat_enabled']:
                self._heartbeat_timer = self.create_timer(
                    1.0 / p['heartbeat_rate_hz'], self._publish_heartbeat)
            self.get_logger().warn(
                f'robot output ENABLED on {p["robot_cmd_topic"]} and '
                f'{p["gait_cmd_topic"]}')
        else:
            self.get_logger().info('locomotion_manager started; robot '
                                   'output disabled (no robot publishers)')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg: Twist) -> None:
        self._cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self._watchdog.feed(self._now())

    def _on_tof(self, msg: Image) -> None:
        # Expect a packed little-endian 32FC1 grid (tof_node, spec 4).
        if msg.encoding != '32FC1' or msg.is_bigendian or \
                msg.height * msg.width == 0 or \
                len(msg.data) != msg.height * msg.width * 4:
            return
        values = memoryview(bytes(msg.data)).cast('f')
        self._tof = [list(values[r * msg.width:(r + 1) * msg.width])
                     for r in range(msg.height)]
        self._tof_time = self._now()

    def _on_imu(self, msg: Imu) -> None:
        self.get_logger().debug('imu sample')

    def _on_odom(self, msg: Odometry) -> None:
        v = msg.twist.twist.linear
        self._stopped.update(self._now(), math.hypot(v.x, v.y))

    def _on_state(self, msg: MissionState) -> None:
        self._on_terrain = msg.state == MissionState.STATE_ON_TERRAIN

    def _command_is_zero(self, t: float) -> bool:
        if self._watchdog.expired(t):
            return True
        tol = self._params['cmd_zero_tolerance']
        return all(abs(v) <= tol for v in self._cmd)

    def _output_velocity(self, t: float) -> Velocity:
        if self._watchdog.expired(t):
            return ZERO
        p = self._params
        if p['tof_stop_enabled']:
            age = math.inf if self._tof_time is None else t - self._tof_time
            if tof_blocked(self._tof, p['tof_rows'], p['tof_stop_distance_m'],
                           age, p['tof_max_age_s']):
                return ZERO
        return clamp(self._cmd, self._limits, self._on_terrain)

    def _publish_output(self) -> None:
        vx, vy, wz = self._output_velocity(self._now())
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        self._robot_pub.publish(msg)

    def _send_code(self, code: int) -> bool:
        if self._gait_pub is None or not allowed(code, self._allow):
            self.get_logger().error(f'code 0x{code:08X} not sent (C6)')
            return False
        self._gait_pub.publish(MotionSimpleCMD(cmd_code=code, size=0, type=0))
        return True

    def _publish_heartbeat(self) -> None:
        self._send_code(self._params['heartbeat_code'])

    def _on_set_gait(self, request: SetGait.Request,
                     response: SetGait.Response) -> SetGait.Response:
        p = self._params
        t = self._now()
        response.success = False
        if not p['robot_output_enabled']:
            response.error = ERR_OUTPUT_DISABLED
        elif not (self._command_is_zero(t) and self._stopped.stopped(t)):
            response.error = ERR_NOT_STOPPED
        else:
            code, error = gait_code(request.gait, p['normal_gait_code'],
                                    p['terrain_gait_code'])
            if code is None:
                response.error = error
            elif not allowed(code, self._allow) or (
                    p['send_moving_mode'] and
                    not allowed(p['moving_mode_code'], self._allow)):
                response.error = ERR_CODE_NOT_ALLOWED
            else:
                if p['send_moving_mode']:
                    self._send_code(p['moving_mode_code'])
                response.success = self._send_code(code)
        level = self.get_logger().info if response.success \
            else self.get_logger().warn
        level(f'set_gait {request.gait}: '
              f'{"sent" if response.success else response.error}')
        return response


def main(args=None) -> None:
    """Run the locomotion manager node."""
    run(LocomotionManagerNode, args)


if __name__ == '__main__':
    main()
