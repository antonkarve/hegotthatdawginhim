"""
Locomotion manager node (SPEC_MISSION_NAV.md 5.8; PLAN_P2_MISSION_NAV.md).

The only node that commands the Lite 3 (C1). Takes the twist_mux output,
applies limits, the watchdog and the ToF stop check (C5), and streams the
result to the robot's /cmd_vel. Serves set_gait: gait switches only from a
stop (C4), and only allow-listed motion-host codes are sent (C6). Robot
output is off unless robot_output_enabled is set (P2-D1); with it off, no
publisher to the robot exists.

Also the gate for launch_seq (SPEC 7.3): /launch_seq/cmd_vel is passed on
to the mux's launch input only in LAUNCH_ALIGN, as a yaw rate alone,
clamped; in every other state it is dropped.
"""

import math
import time
from typing import List, Optional

from geometry_msgs.msg import Twist
from lite3_interfaces.msg import MissionState
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.imu_guard import ImuGuard, imu_stamp_s
from lite3_mission_nav_common.pose_speed import PoseSpeed
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, INTEGER_ARRAY, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.srv import SetGait
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Int32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener
from transfer_interfaces.msg import MotionSimpleCMD

from lite3_locomotion.core.gait import (
    AI_EXIT, allow_list_for, allowed, plan_gait, read_ai_state,
    write_ai_state)
from lite3_locomotion.core.limits import (
    clamp, launch_yaw, Limits, no_reverse_at_start, StoppedDetector,
    tof_blocked, Velocity, Watchdog, ZERO)
from lite3_locomotion.core.unstick import (
    choose_escape, EscapeMove, NO_PROGRESS, ProgressWatch, TurnStallDetector,
    UnstickParams)

# States in which Nav2 drives and a stuck turn is escaped by a step.
NAV_STATES = (MissionState.STATE_EXPLORING, MissionState.STATE_APPROACHING,
              MissionState.STATE_FINISHING)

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
            'imu_norm_tol': DOUBLE,
            'imu_max_rate_rps': DOUBLE,
            'imu_max_gap_s': DOUBLE,
            'imu_confirm_samples': INTEGER,
            'odom_topic': STRING,
            'mission_state_topic': STRING,
            'start_no_reverse': BOOL,
            'launch_cmd_topic': STRING,
            'launch_mux_topic': STRING,
            'launch_max_angular_rps': DOUBLE,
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
            'stopped_max_age_s': DOUBLE,
            'normal_gait_code': INTEGER,
            'terrain_gait_code': INTEGER,
            'allowed_codes': INTEGER_ARRAY,
            'lab_ai_gait': BOOL,
            'stairs_gait_enabled': BOOL,
            'stairs_cells_set': BOOL,
            'stairs_cells': INTEGER_ARRAY,
            'stairs_cells_topic': STRING,
            'manual_zero_count': INTEGER,
            'cell_pitch_m': DOUBLE,
            'arena_frame': STRING,
            'footprint_frame': STRING,
            'ai_step_delay_s': DOUBLE,
            'ai_state_file': STRING,
            'send_moving_mode': BOOL,
            'moving_mode_code': INTEGER,
            'heartbeat_enabled': BOOL,
            'heartbeat_rate_hz': DOUBLE,
            'heartbeat_code': INTEGER,
            'tof_stop_enabled': BOOL,
            'tof_stop_distance_m': DOUBLE,
            'tof_max_age_s': DOUBLE,
            'tof_rows': INTEGER_ARRAY,
            'shutdown_zero_count': INTEGER,
            'odom_speed_window_s': DOUBLE,
            'shutdown_zero_period_s': DOUBLE,
            'scan_topic': STRING,
            'keepout_mask_topic': STRING,
            'map_frame': STRING,
            'keepout_near_m': DOUBLE,
            'scan_max_age_s': DOUBLE,
            'unstick_enabled': BOOL,
            'unstick_cooldown_s': DOUBLE,
            'unstick_turn_min_rps': DOUBLE,
            'unstick_translate_max_mps': DOUBLE,
            'unstick_blocked_window_s': DOUBLE,
            'unstick_blocked_min_turn_rad': DOUBLE,
            'unstick_blocked_max_ratio': DOUBLE,
            'unstick_repeat_window_s': DOUBLE,
            'unstick_repeat_turns': INTEGER,
            'unstick_turn_gap_s': DOUBLE,
            'unstick_body_length_m': DOUBLE,
            'unstick_body_width_m': DOUBLE,
            'unstick_margin_m': DOUBLE,
            'unstick_escape_distance_m': DOUBLE,
            'unstick_escape_min_m': DOUBLE,
            'unstick_escape_speed_mps': DOUBLE,
            'unstick_escape_timeout_s': DOUBLE,
            'unstick_stop_clearance_m': DOUBLE,
            'unstick_stall_s': DOUBLE,
            'unstick_stall_move_m': DOUBLE,
            'unstick_stall_turn_rad': DOUBLE,
        })
        p = self._params
        if p['output_rate_hz'] <= 0.0 or p['heartbeat_rate_hz'] <= 0.0:
            raise ValueError('output_rate_hz and heartbeat_rate_hz must be > 0')
        self._limits = Limits(p['max_linear_mps'], p['max_lateral_mps'],
                              p['max_angular_rps'],
                              p['terrain_max_speed_mps'])
        self._watchdog = Watchdog(p['watchdog_timeout_s'])
        self._stopped = StoppedDetector(p['stopped_speed_mps'],
                                        p['stopped_hold_s'],
                                        p['stopped_max_age_s'])
        self._pose_speed = PoseSpeed(p['odom_speed_window_s'])
        self._allow = allow_list_for(
            p['allowed_codes'], p['lab_ai_gait'] or p['stairs_gait_enabled'])
        # Stairs cells for the cell rule: from the stairs registry; the
        # parameter is for tests and lab runs only (a layout value).
        flat = list(p['stairs_cells']) if p['stairs_cells_set'] else []
        if len(flat) % 2:
            raise ValueError('stairs_cells must be [i, j, i, j, ...]')
        self._param_cells = list(zip(flat[0::2], flat[1::2]))
        self._stairs_cells = list(self._param_cells)
        # MANUAL (declared intervention): no velocity, no heartbeat, so the
        # remote drives. The stream ends with zeros, as at shutdown.
        self._manual = False
        self._manual_zeros_left = 0
        # AI state as last commanded (P4-D6); the robot's own state report
        # through transfer is UNVERIFIED (spec 2.7).
        # The process forgets it at a restart while the robot stays in AI
        # (e.g. after an aborted stairs crossing), and the next normal gait
        # would go out without exit AI: kept in ai_state_file if one is set.
        self._in_ai = read_ai_state(p['ai_state_file'])
        if self._in_ai:
            self.get_logger().warn(
                'AI state left on by the last run: the next normal gait '
                'request sends exit AI first')
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._pending_codes: List[int] = []
        self._step_timer = None
        if p['lab_ai_gait']:
            self.get_logger().warn('lab_ai_gait ON: gait requests use the AI '
                                   'state (lab only; not competition-legal '
                                   'outside the stairs cells)')
        if p['robot_output_enabled'] and not p['heartbeat_enabled']:
            self.get_logger().warn(
                'robot output ON without the heartbeat: the Lite 3 ignores '
                'velocity commands (mission_nav.launch.py turns both on '
                'with robot_output:=true)')
        self._cmd: Velocity = ZERO
        self._on_terrain = False
        # The terrain gait as last commanded: its speed limit holds for as
        # long as it is on, whatever the mission state (a crossing may end
        # with the robot still on a tile, in doubt).
        self._terrain_gait = False
        self._tof: Optional[List[List[float]]] = None
        self._tof_time: Optional[float] = None
        # Stuck turns (core/unstick.py): heading, position and scan points.
        self._unstick = UnstickParams(
            turn_min_rps=p['unstick_turn_min_rps'],
            translate_max_mps=p['unstick_translate_max_mps'],
            blocked_window_s=p['unstick_blocked_window_s'],
            blocked_min_turn_rad=p['unstick_blocked_min_turn_rad'],
            blocked_max_ratio=p['unstick_blocked_max_ratio'],
            repeat_window_s=p['unstick_repeat_window_s'],
            repeat_turns=p['unstick_repeat_turns'],
            turn_gap_s=p['unstick_turn_gap_s'],
            body_length_m=p['unstick_body_length_m'],
            body_width_m=p['unstick_body_width_m'],
            margin_m=p['unstick_margin_m'],
            escape_distance_m=p['unstick_escape_distance_m'],
            escape_min_m=p['unstick_escape_min_m'],
            escape_speed_mps=p['unstick_escape_speed_mps'],
            escape_timeout_s=p['unstick_escape_timeout_s'],
            stop_clearance_m=p['unstick_stop_clearance_m'])
        self._imu_guard = ImuGuard(
            self._params['imu_norm_tol'], self._params['imu_max_rate_rps'],
            self._params['imu_max_gap_s'], self._params['imu_confirm_samples'])
        self._stall = TurnStallDetector(self._unstick)
        self._progress = ProgressWatch(p['unstick_stall_s'],
                                       p['unstick_stall_move_m'],
                                       p['unstick_stall_turn_rad'])
        self._escape: Optional[EscapeMove] = None
        self._cooldown_until = -math.inf
        self._nav = False
        self._yaw: Optional[float] = None
        self._xy: Optional[tuple] = None
        self._scan_points: Optional[list] = None
        self._scan_time: Optional[float] = None
        self._scan_frame_warned = False
        self._keepout_xy = np.zeros((0, 2))     # keepout cell centres, map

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
        self._launch_align = False
        self._launch_pub = self.create_publisher(
            Twist, p['launch_mux_topic'], CMD_QOS_DEPTH)
        self._launch_sub = self.create_subscription(
            Twist, p['launch_cmd_topic'], self._on_launch_cmd,
            contract_qos.LAUNCH_CMD)
        self._stairs_sub = self.create_subscription(
            Int32MultiArray, p['stairs_cells_topic'], self._on_stairs_cells,
            contract_qos.LATCHED)
        self._scan_sub = None
        if p['unstick_enabled']:
            self._scan_sub = self.create_subscription(
                LaserScan, p['scan_topic'], self._on_scan,
                qos_profile_sensor_data)
            self._keepout_sub = self.create_subscription(
                OccupancyGrid, p['keepout_mask_topic'], self._on_keepout,
                contract_qos.LATCHED)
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
        q = msg.orientation
        if not self._imu_guard.accept(imu_stamp_s(msg), (q.x, q.y, q.z, q.w)):
            return
        self._yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_scan(self, msg: LaserScan) -> None:
        # Obstacle points in the footprint frame, for the escape step.
        if msg.header.frame_id != self._params['footprint_frame']:
            if not self._scan_frame_warned:
                self._scan_frame_warned = True
                self.get_logger().warn(
                    f'scan in {msg.header.frame_id}, not '
                    f'{self._params["footprint_frame"]}: no escape steps')
            return
        pts = []
        a = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                pts.append((r * math.cos(a), r * math.sin(a)))
            a += msg.angle_increment
        self._scan_points = pts
        self._scan_time = self._now()

    def _on_keepout(self, msg: OccupancyGrid) -> None:
        # Keepout cells are open floor to the lidar: the escape step must
        # treat them as obstacles (run2, 25 Nov: a step forward would have
        # entered the closed terrain cell). The registry's mask is axis
        # aligned in the map frame.
        if msg.header.frame_id != self._params['map_frame']:
            return
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int16).reshape(
            info.height, info.width)
        rows, cols = np.nonzero(data >= 50)
        self._keepout_xy = np.c_[
            info.origin.position.x + (cols + 0.5) * info.resolution,
            info.origin.position.y + (rows + 0.5) * info.resolution]

    def _keepout_points(self) -> list:
        """Keepout cell centres near the robot, in the footprint frame."""
        if not len(self._keepout_xy):
            return []
        p = self._params
        try:
            t = self._tf_buffer.lookup_transform(
                p['map_frame'], p['footprint_frame'], Time())
        except TransformException:
            return []
        tr, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        d = self._keepout_xy - (tr.x, tr.y)
        c, s = math.cos(yaw), math.sin(yaw)
        bx = c * d[:, 0] + s * d[:, 1]
        by = -s * d[:, 0] + c * d[:, 1]
        near = np.hypot(bx, by) <= p['keepout_near_m']
        return list(zip(bx[near].tolist(), by[near].tolist()))

    def _on_odom(self, msg: Odometry) -> None:
        # Speed from pose change: the robot's odometry twist holds its last
        # value when it stops (robot session 2026-11-20).
        t = self._now()
        p = msg.pose.pose.position
        self._xy = (p.x, p.y)
        speed = self._pose_speed.update(t, p.x, p.y)
        if speed is not None:
            self._stopped.update(t, speed)

    def _on_state(self, msg: MissionState) -> None:
        launch_align = msg.state == MissionState.STATE_LAUNCH_ALIGN
        if self._launch_align and not launch_align:
            # Leaving the state: the launch input stops at once, not after
            # the mux timeout.
            self._launch_pub.publish(Twist())
            self.get_logger().info('LAUNCH_ALIGN ended: launch_seq input '
                                   'closed')
        elif launch_align and not self._launch_align:
            self.get_logger().info('LAUNCH_ALIGN: launch_seq yaw passed on')
        self._launch_align = launch_align
        self._on_terrain = msg.state == MissionState.STATE_ON_TERRAIN
        self._nav = msg.state in NAV_STATES
        manual = msg.state == MissionState.STATE_MANUAL
        if manual and not self._manual:
            self._manual_zeros_left = max(1, self._params['manual_zero_count'])
            self.get_logger().warn('MANUAL: robot output stops (velocity '
                                   'and heartbeat); the remote drives')
        elif self._manual and not manual:
            self.get_logger().warn('MANUAL ended: robot output resumes')
        self._manual = manual

    def _on_launch_cmd(self, msg: Twist) -> None:
        """Pass launch_seq's yaw to the mux, only in LAUNCH_ALIGN."""
        if not self._launch_align:
            return
        out = Twist()
        out.angular.z = launch_yaw(
            msg.angular.z, self._params['launch_max_angular_rps'])
        self._launch_pub.publish(out)

    def _on_stairs_cells(self, msg: Int32MultiArray) -> None:
        flat = list(msg.data)
        if len(flat) % 2:
            return
        self._stairs_cells = self._param_cells + \
            [c for c in zip(flat[0::2], flat[1::2])
             if c not in self._param_cells]

    def _command_is_zero(self, t: float) -> bool:
        if self._watchdog.expired(t):
            return True
        tol = self._params['cmd_zero_tolerance']
        return all(abs(v) <= tol for v in self._cmd)

    def _output_velocity(self, t: float) -> Velocity:
        if self._watchdog.expired(t):
            return ZERO
        return self._checked(t, self._cmd)

    def _checked(self, t: float, cmd: Velocity) -> Velocity:
        """Apply the ToF stop check and limits to any command sent."""
        p = self._params
        if p['tof_stop_enabled']:
            age = math.inf if self._tof_time is None else t - self._tof_time
            if tof_blocked(self._tof, p['tof_rows'], p['tof_stop_distance_m'],
                           age, p['tof_max_age_s']):
                return ZERO
        return clamp(cmd, self._limits,
                     self._on_terrain or self._terrain_gait)

    def _fresh_points(self, t: float) -> Optional[list]:
        """Scan points plus nearby keepout cells; None if the scan is old."""
        if self._scan_time is None or \
                t - self._scan_time > self._params['scan_max_age_s']:
            return None
        return self._scan_points + self._keepout_points()

    def _unstuck(self, t: float, out: Velocity) -> Velocity:
        """
        Replace the output by an escape step once turning is stuck.

        Only while Nav2 drives (NAV_STATES). The step ends on distance,
        timeout, an obstacle in its path or a stale scan, then the normal
        command stream resumes; a zero command is sent on the tick it ends.
        """
        if not self._params['unstick_enabled'] or not self._nav or \
                self._yaw is None:
            self._stall.reset()
            self._progress.reset()
            if self._escape is not None:
                self.get_logger().warn('unstick: step stopped (left the '
                                       'navigation states)')
                self._escape = None
            return out
        if self._escape is not None:
            pts = self._fresh_points(t)
            v = self._escape.step(t, self._xy, pts if pts is not None else [])
            if pts is None and self._escape.result is None:
                self._escape.result = 'no fresh scan'
            if self._escape.result is not None:
                self.get_logger().warn(
                    f'unstick: step {self._escape.direction} ended: '
                    f'{self._escape.result}')
                self._escape = None
                self._stall.reset()
                self._progress.reset()
                self._cooldown_until = t + self._params['unstick_cooldown_s']
                return ZERO
            return self._checked(t, v)
        if t < self._cooldown_until:
            return out
        reason = self._stall.update(t, out, self._yaw)
        if reason is None and self._xy is not None and \
                self._progress.update(t, self._xy, self._yaw):
            reason = NO_PROGRESS
        if reason is None:
            return out
        self._stall.reset()
        self._progress.reset()
        self._cooldown_until = t + self._params['unstick_cooldown_s']
        pts = self._fresh_points(t)
        choice = None if pts is None else choose_escape(pts, self._unstick)
        if choice is None:
            self.get_logger().warn(
                f'unstick: {reason}, but no room to step'
                f'{" (no fresh scan)" if pts is None else ""}')
            return out
        direction, dist, room = choice
        free = ', '.join(f'{d} {r:.2f}' for d, r in room)
        self.get_logger().warn(
            f'unstick: {reason}; stepping {direction} {dist:.2f} m '
            f'(free travel m: {free})')
        self._escape = EscapeMove(direction, dist, t, self._xy, self._unstick)
        return ZERO

    def _publish_output(self) -> None:
        if self._manual:
            if self._manual_zeros_left > 0:
                self._manual_zeros_left -= 1
                self._robot_pub.publish(Twist())
            return
        t = self._now()
        vx, vy, wz = self._unstuck(t, self._output_velocity(t))
        if self._params['start_no_reverse'] and vx < 0.0:
            # Hard rule (owner, 2026-11-26): never backwards in the start
            # cell, whatever asked for it (Nav2's back-up, a behaviour, the
            # escape step).
            held = no_reverse_at_start(vx, self._robot_cell())
            if held != vx:
                self.get_logger().warn(
                    f'backward command {vx:.2f} m/s refused in the start '
                    'cell', throttle_duration_sec=2.0)
            vx = held
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        self._robot_pub.publish(msg)

    def destroy_node(self) -> None:
        """
        Send zero velocity before shutting down, then destroy the node.

        The robot's motion host may hold the last velocity it received; a
        launch stopped mid-motion once left 0.1 m/s standing (robot session
        2026-11-20), so the stream always ends with zeros.
        """
        if self._robot_pub is not None:
            p = self._params
            for _ in range(max(1, p['shutdown_zero_count'])):
                self._robot_pub.publish(Twist())
                time.sleep(p['shutdown_zero_period_s'])
            self.get_logger().info('robot output: zero velocity sent at '
                                   'shutdown')
        super().destroy_node()

    def _send_code(self, code: int) -> bool:
        if self._gait_pub is None or not allowed(code, self._allow):
            self.get_logger().error(f'code 0x{code:08X} not sent (C6)')
            return False
        self._gait_pub.publish(MotionSimpleCMD(cmd_code=code, size=0, type=0))
        return True

    def _set_in_ai(self, in_ai: bool) -> None:
        """Remember the AI state as last commanded, across restarts."""
        if in_ai == self._in_ai:
            return
        self._in_ai = in_ai
        if not write_ai_state(self._params['ai_state_file'], in_ai):
            self.get_logger().error(
                f'AI state not saved to {self._params["ai_state_file"]}')

    def _queue_codes(self, codes: List[int]) -> None:
        """Send the remaining codes one per ai_step_delay_s."""
        self._pending_codes = list(codes)
        if self._step_timer is not None:
            self._step_timer.cancel()
            self._step_timer = None
        if self._pending_codes:
            self._step_timer = self.create_timer(
                self._params['ai_step_delay_s'], self._send_next_code)

    def _send_next_code(self) -> None:
        if self._pending_codes and not self._command_is_zero(self._now()):
            self.get_logger().error('gait sequence dropped: robot commanded '
                                    'to move (C4)')
            self._pending_codes = []
        if not self._pending_codes:
            if self._step_timer is not None:
                self._step_timer.cancel()
                self._step_timer = None
            return
        self._send_code(self._pending_codes.pop(0))

    def _publish_heartbeat(self) -> None:
        if not self._manual:
            self._send_code(self._params['heartbeat_code'])

    def _robot_cell(self):
        """Return the robot's arena cell (i, j), or None without TF."""
        p = self._params
        try:
            t = self._tf_buffer.lookup_transform(
                p['arena_frame'], p['footprint_frame'], Time())
        except TransformException:
            return None
        pitch = p['cell_pitch_m']
        tr = t.transform.translation
        return int(round(tr.x / pitch)), int(round(tr.y / pitch))

    def _on_set_gait(self, request: SetGait.Request,
                     response: SetGait.Response) -> SetGait.Response:
        p = self._params
        t = self._now()
        response.success = False
        if not p['robot_output_enabled']:
            response.error = ERR_OUTPUT_DISABLED
        elif self._manual:
            response.error = 'manual'
        elif not (self._command_is_zero(t) and self._stopped.stopped(t)):
            response.error = ERR_NOT_STOPPED
        else:
            if request.gait == SetGait.Request.GAIT_STAIRS and \
                    not p['stairs_gait_enabled']:
                codes, error, in_ai = [], 'not_supported', self._in_ai
            else:
                codes, error, in_ai = plan_gait(
                    request.gait, self._in_ai, p['normal_gait_code'],
                    p['terrain_gait_code'], p['lab_ai_gait'],
                    self._robot_cell(), self._stairs_cells)
            if error:
                response.error = error
            elif not codes:
                response.success = True        # already in that gait state
            elif not all(allowed(c, self._allow) for c in codes) or (
                    p['send_moving_mode'] and
                    not allowed(p['moving_mode_code'], self._allow)):
                response.error = ERR_CODE_NOT_ALLOWED
            else:
                if p['send_moving_mode'] and not in_ai:
                    if codes[0] == AI_EXIT:
                        # Normal-mode commands are valid only outside the AI
                        # state (spec 2.7): after exit AI, before the gait.
                        codes = [AI_EXIT, p['moving_mode_code']] + codes[1:]
                    else:
                        self._send_code(p['moving_mode_code'])
                response.success = self._send_code(codes[0])
                self._queue_codes(codes[1:])
                if response.success:
                    self._set_in_ai(in_ai)
        if response.success:
            self._terrain_gait = \
                request.gait == SetGait.Request.GAIT_TERRAIN
            self.get_logger().info(f'set_gait {request.gait}: sent')
        else:
            self.get_logger().warn(
                f'set_gait {request.gait}: {response.error}')
        return response


def main(args=None) -> None:
    """Run the locomotion manager node."""
    run(LocomotionManagerNode, args)


if __name__ == '__main__':
    main()
