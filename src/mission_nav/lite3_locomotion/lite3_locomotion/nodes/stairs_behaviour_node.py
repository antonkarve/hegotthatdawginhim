"""
Stairs behaviour node (SPEC_MISSION_NAV.md 2.7 and 5.9; P4 plan task 7).

Serves /mission_nav/cross_stairs. A control timer steps the ROS-free
crossing state machine (core/stairs_crossing.py) with the latest ToF frame
and IMU sample, publishes its velocity on /cmd_vel/behaviour and carries out
its requests: the stairs and normal gaits through the locomotion manager's
set_gait, and the SLAM pause through slam_toolbox (read the
paused_new_measurements parameter, toggle only if needed; spec 2.7). The
goal's execute coroutine waits on a future, so the executor keeps running.
Every finish path ends with a zero velocity. With tof_enabled false the
ToF is not subscribed and the crossing uses the lidar slice and IMU pitch
only (core/stairs_crossing.py).
"""

import array
import math
from typing import Optional

import numpy as np

from geometry_msgs.msg import Twist
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, INTEGER, INTEGER_ARRAY, STRING,
    declare_typed)
from lite3_mission_nav_common.imu_guard import ImuGuard, imu_stamp_s
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.action import CrossStairs
from lite3_mission_nav_interfaces.srv import SetGait
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionServer, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Image, Imu, LaserScan
from slam_toolbox.srv import Pause
from tf2_ros import Buffer, TransformException, TransformListener

from lite3_locomotion.core.stairs import (
    corridor_ahead, rail_offset, RailWindow, StairsParams)
from lite3_locomotion.core.stairs_crossing import (
    CrossingMachine, CrossingParams, Inputs, REQ_NORMAL_GAIT, REQ_PAUSE_SLAM,
    REQ_RESUME_SLAM, REQ_STAIRS_GAIT)
from lite3_locomotion.core.tof_geometry import points_level, ToFMount

CMD_QOS_DEPTH = 1
SLAM_PAUSED_PARAM = 'paused_new_measurements'


def _rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                      1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


class StairsBehaviourNode(Node):
    """Crosses confirmed stairs with the AI basic gait (spec 2.7)."""

    def __init__(self) -> None:
        super().__init__('stairs_behaviour')
        p = self._params = declare_typed(self, {
            'cross_stairs_action': STRING,
            'cmd_vel_topic': STRING,
            'tof_topic': STRING,
            'imu_topic': STRING,
            'imu_norm_tol': DOUBLE,
            'imu_max_rate_rps': DOUBLE,
            'imu_max_gap_s': DOUBLE,
            'imu_confirm_samples': INTEGER,
            'set_gait_service': STRING,
            'slam_pause_enabled': BOOL,
            'slam_pause_service': STRING,
            'slam_param_service': STRING,
            'control_period_s': DOUBLE,
            'climb_speed_mps': DOUBLE,
            'max_heading_error_rad': DOUBLE,
            'crossing_timeout_s': DOUBLE,
            'exit_level_frames': INTEGER,
            'exit_max_pitch_rad': DOUBLE,
            'abort_max_pitch_rad': DOUBLE,
            'abort_pitch_hold_s': DOUBLE,
            'tof_lineup_left_columns': INTEGER_ARRAY,
            'tof_lineup_right_columns': INTEGER_ARRAY,
            'lineup_tol_m': DOUBLE,
            'min_rise_m': DOUBLE,
            'max_rise_m': DOUBLE,
            'floor_tol_m': DOUBLE,
            'lineup_gain': DOUBLE,
            'heading_gain': DOUBLE,
            'max_turn_rps': DOUBLE,
            'lineup_timeout_s': DOUBLE,
            'lineup_settle_ticks': INTEGER,
            'confirm_timeout_s': DOUBLE,
            'request_timeout_s': DOUBLE,
            'data_timeout_s': DOUBLE,
            'tof_mount_xyz': DOUBLE_ARRAY,
            'tof_mount_pitch_rad': DOUBLE,
            'tof_fov_deg': DOUBLE,
            'tof_radial': BOOL,
            'base_height_m': DOUBLE,
            'lidar_confirm_enabled': BOOL,
            'scan_topic': STRING,
            'scan_corridor_half_width_m': DOUBLE,
            'scan_min_range_m': DOUBLE,
            'scan_margin_m': DOUBLE,
            'min_tread_m': DOUBLE,
            'scan_wall_min_hits': INTEGER,
            'confirm_ticks': INTEGER,
            'tof_confirm_max_m': DOUBLE,
            'exit_near_m': DOUBLE,
            'climb_min_pitch_rad': DOUBLE,
            'gait_settle_s': DOUBLE,
            'stop_hold_s': DOUBLE,
            'exit_clear_m': DOUBLE,
            'exit_front_min_m': DOUBLE,
            'turn_tol_rad': DOUBLE,
            'align_tol_m': DOUBLE,
            'align_gain': DOUBLE,
            'align_speed_mps': DOUBLE,
            'min_confirm_m': DOUBLE,
            'backoff_speed_mps': DOUBLE,
            'backoff_max_s': DOUBLE,
            'map_frame': STRING,
            'footprint_frame': STRING,
            'face_tol_m': DOUBLE,
            'step_max_height_m': DOUBLE,
            'tof_enabled': BOOL,
            'heading_lineup_tol_rad': DOUBLE,
            'notof_wall_max_m': DOUBLE,
            'notof_descent_max_m': DOUBLE,
            'notof_lineup_back_m': DOUBLE,
            'rail_centre_enabled': BOOL,
            'rail_tol_m': DOUBLE,
            'rail_max_offset_m': DOUBLE,
            'rail_forward_min_m': DOUBLE,
            'rail_forward_max_m': DOUBLE,
            'rail_side_min_m': DOUBLE,
            'rail_side_max_m': DOUBLE,
            'rail_min_hits': INTEGER,
            'rail_side_percentile': DOUBLE,
            'rail_width_min_m': DOUBLE,
            'rail_width_max_m': DOUBLE,
        })
        if p['control_period_s'] <= 0.0:
            raise ValueError('control_period_s must be positive')
        self._mount = ToFMount(tuple(p['tof_mount_xyz']),
                               p['tof_mount_pitch_rad'],
                               math.radians(p['tof_fov_deg']), 8,
                               p['tof_radial'])
        self._cparams = CrossingParams(
            stairs=StairsParams(
                lineup_tol_m=p['lineup_tol_m'], min_rise_m=p['min_rise_m'],
                max_rise_m=p['max_rise_m'], floor_tol_m=p['floor_tol_m'],
                exit_level_frames=p['exit_level_frames'],
                exit_max_pitch_rad=p['exit_max_pitch_rad'],
                abort_max_pitch_rad=p['abort_max_pitch_rad'],
                abort_pitch_hold_s=p['abort_pitch_hold_s'],
                max_heading_error_rad=p['max_heading_error_rad'],
                crossing_timeout_s=p['crossing_timeout_s'],
                scan_min_range_m=p['scan_min_range_m'],
                scan_margin_m=p['scan_margin_m'],
                min_tread_m=p['min_tread_m'],
                scan_wall_min_hits=p['scan_wall_min_hits'],
                tof_confirm_max_m=p['tof_confirm_max_m'],
                exit_near_m=p['exit_near_m'],
                climb_min_pitch_rad=p['climb_min_pitch_rad'],
                face_tol_m=p['face_tol_m'],
                step_max_height_m=p['step_max_height_m']),
            side=8, left_cols=tuple(p['tof_lineup_left_columns']),
            right_cols=tuple(p['tof_lineup_right_columns']),
            climb_speed_mps=p['climb_speed_mps'],
            lineup_gain=p['lineup_gain'], heading_gain=p['heading_gain'],
            max_turn_rps=p['max_turn_rps'],
            lineup_timeout_s=p['lineup_timeout_s'],
            lineup_settle_ticks=p['lineup_settle_ticks'],
            confirm_timeout_s=p['confirm_timeout_s'],
            request_timeout_s=p['request_timeout_s'],
            data_timeout_s=p['data_timeout_s'],
            lidar_confirm=p['lidar_confirm_enabled'],
            confirm_ticks=p['confirm_ticks'],
            gait_settle_s=p['gait_settle_s'],
            stop_hold_s=p['stop_hold_s'],
            exit_clear_m=p['exit_clear_m'],
            exit_front_min_m=p['exit_front_min_m'],
            turn_tol_rad=p['turn_tol_rad'],
            align_tol_m=p['align_tol_m'],
            align_gain=p['align_gain'],
            align_speed_mps=p['align_speed_mps'],
            min_confirm_m=p['min_confirm_m'],
            backoff_speed_mps=p['backoff_speed_mps'],
            backoff_max_s=p['backoff_max_s'],
            tof_enabled=p['tof_enabled'],
            heading_lineup_tol_rad=p['heading_lineup_tol_rad'],
            notof_wall_max_m=p['notof_wall_max_m'],
            notof_descent_max_m=p['notof_descent_max_m'],
            notof_lineup_back_m=p['notof_lineup_back_m'],
            rail_centre=p['rail_centre_enabled'],
            rail_tol_m=p['rail_tol_m'],
            rail_max_offset_m=p['rail_max_offset_m'])
        self._rail_window = RailWindow(
            p['rail_forward_min_m'], p['rail_forward_max_m'],
            p['rail_side_min_m'], p['rail_side_max_m'], p['rail_min_hits'],
            p['rail_side_percentile'], p['rail_width_min_m'],
            p['rail_width_max_m'])
        self._rail_offset: Optional[float] = None
        self._rail_logged = False
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._heading: Optional[float] = None   # crossing direction, map
        self._line_xy = (0.0, 0.0)              # a point on the crossing line
        self._scan_ahead: Optional[np.ndarray] = None
        self._scan_t = -math.inf
        self._tof: Optional[list] = None
        self._tof_t = -math.inf
        self._roll = self._pitch = self._yaw = 0.0
        self._imu_guard = ImuGuard(
            self._params['imu_norm_tol'], self._params['imu_max_rate_rps'],
            self._params['imu_max_gap_s'], self._params['imu_confirm_samples'])
        self._machine: Optional[CrossingMachine] = None
        self._goal: Optional[ServerGoalHandle] = None
        self._done: Optional[Future] = None
        self._replies: dict = {}
        self._cmd_pub = self.create_publisher(Twist, p['cmd_vel_topic'],
                                              CMD_QOS_DEPTH)
        if p['tof_enabled']:
            self.create_subscription(Image, p['tof_topic'], self._on_tof,
                                     qos_profile_sensor_data)
        self.create_subscription(Imu, p['imu_topic'], self._on_imu,
                                 qos_profile_sensor_data)
        # Without the ToF the slice is the only step-or-wall check.
        if p['lidar_confirm_enabled'] or not p['tof_enabled']:
            self.create_subscription(LaserScan, p['scan_topic'],
                                     self._on_scan, qos_profile_sensor_data)
        self._gait = self.create_client(SetGait, p['set_gait_service'])
        self._slam_pause = self.create_client(Pause, p['slam_pause_service'])
        self._slam_param = self.create_client(GetParameters,
                                              p['slam_param_service'])
        self._server = ActionServer(
            self, CrossStairs, p['cross_stairs_action'], self._execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(p['control_period_s'], self._tick)
        self.get_logger().info('stairs_behaviour ready')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_tof(self, msg: Image) -> None:
        if msg.encoding != '32FC1' or msg.width * msg.height != 64:
            return
        self._tof = list(array.array('f', bytes(msg.data)))
        self._tof_t = self._now()

    def _heading_and_offset(self):
        """
        Return the robot's pose relative to the crossing line.

        (crossing direction - yaw, metres left of the line, metres past the
        line-up point along it), all from the map pose; (None, None, None)
        without a direction or TF.
        """
        if self._heading is None:
            return None, None, None
        p = self._params
        try:
            tf = self._tf_buffer.lookup_transform(
                p['map_frame'], p['footprint_frame'], Time())
        except TransformException:
            return None, None, None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        dx = tf.transform.translation.x - self._line_xy[0]
        dy = tf.transform.translation.y - self._line_xy[1]
        h = self._heading
        return (h - yaw, -math.sin(h) * dx + math.cos(h) * dy,
                math.cos(h) * dx + math.sin(h) * dy)

    def _on_scan(self, msg: LaserScan) -> None:
        # The slice is in base_footprint: x forward, level (slice.yaml).
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        xy = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        self._scan_ahead = corridor_ahead(
            xy, self._params['scan_corridor_half_width_m'])
        self._rail_offset = rail_offset(xy, self._rail_window)
        self._scan_t = self._now()

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        if self._imu_guard.accept(imu_stamp_s(msg), (q.x, q.y, q.z, q.w)):
            self._roll, self._pitch, self._yaw = _rpy(q)

    async def _execute(self, goal: ServerGoalHandle) -> CrossStairs.Result:
        if self._machine is not None:
            goal.abort()
            return CrossStairs.Result(success=False, error='busy')
        self._goal = goal
        self._replies = {}
        self._done = Future()
        # A crossing direction comes with a line-up pose in a named frame.
        self._heading = goal.request.crossing_heading \
            if goal.request.lineup_pose.header.frame_id else None
        lp = goal.request.lineup_pose.pose.position
        self._line_xy = (lp.x, lp.y)
        self._rail_logged = False
        self._machine = CrossingMachine(self._cparams, self._now())
        self.get_logger().info('stairs crossing started')
        return await self._done

    def _finish(self, success: bool, error: str, canceled: bool = False):
        self._cmd_pub.publish(Twist())
        result = CrossStairs.Result(
            success=success, error=error,
            engaged=self._machine is not None and self._machine.engaged)
        if canceled:
            self._goal.canceled()
        elif success:
            self._goal.succeed()
        else:
            self._goal.abort()
        self.get_logger().info(
            f'stairs crossing {"done" if success else "ended"}: '
            f'{error or "success"}')
        self._machine = None
        self._done.set_result(result)

    def _tick(self) -> None:
        m = self._machine
        if m is None:
            return
        if self._goal.is_cancel_requested:
            self._finish(False, 'canceled', canceled=True)
            return
        t = self._now()
        pts = None if self._tof is None else points_level(
            self._tof, self._mount, self._roll, self._pitch,
            self._params['base_height_m'])
        replies, self._replies = self._replies, {}
        out = m.step(Inputs(t, self._tof, pts, t - self._tof_t, self._yaw,
                            self._pitch, replies, self._scan_ahead,
                            t - self._scan_t, *self._heading_and_offset(),
                            self._rail_offset))
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = out.vx, out.vy, out.wz
        self._cmd_pub.publish(tw)
        self._goal.publish_feedback(CrossStairs.Feedback(stage=out.stage))
        if m.rail_centred is not None and not self._rail_logged:
            self._rail_logged = True
            self.get_logger().info(
                'centred between the sides of the stairs' if m.rail_centred
                else 'no stairs sides in the scan: position from the map')
        for req in out.requests:
            self._start_request(req)
        if out.finished:
            self._finish(out.success, out.error)

    # Requests

    def _reply(self, name: str, ok: bool, error: str = '') -> None:
        self._replies[name] = (ok, error)

    def _start_request(self, name: str) -> None:
        if name in (REQ_STAIRS_GAIT, REQ_NORMAL_GAIT):
            gait = SetGait.Request.GAIT_STAIRS if name == REQ_STAIRS_GAIT \
                else SetGait.Request.GAIT_NORMAL
            if not self._gait.service_is_ready():
                self._reply(name, False, 'set_gait not available')
                return
            fut = self._gait.call_async(SetGait.Request(gait=gait))
            fut.add_done_callback(lambda f: self._on_gait(name, f))
        elif name in (REQ_PAUSE_SLAM, REQ_RESUME_SLAM):
            self._set_slam_paused(name, name == REQ_PAUSE_SLAM)

    def _on_gait(self, name: str, fut) -> None:
        res = fut.result()
        if res is None:
            self._reply(name, False, 'no response')
        else:
            self._reply(name, res.success, res.error)

    def _set_slam_paused(self, name: str, want: bool) -> None:
        if not self._params['slam_pause_enabled']:
            self._reply(name, True)
            return
        if not (self._slam_param.service_is_ready() and
                self._slam_pause.service_is_ready()):
            self._reply(name, False, 'slam_toolbox not available')
            return
        req = GetParameters.Request(names=[SLAM_PAUSED_PARAM])
        self._slam_param.call_async(req).add_done_callback(
            lambda f: self._on_slam_state(name, want, f))

    def _on_slam_state(self, name: str, want: bool, fut) -> None:
        res = fut.result()
        if res is None or not res.values:
            self._reply(name, False, 'slam pause state unknown')
            return
        if res.values[0].bool_value == want:
            self._reply(name, True)
            return
        # The service toggles; its response is not the new state (spec 2.7).
        self._slam_pause.call_async(Pause.Request()).add_done_callback(
            lambda f: self._reply(name, f.result() is not None,
                                  '' if f.result() is not None
                                  else 'pause call failed'))

    def destroy_node(self) -> None:
        """Stop the robot, destroy the action server, then the node."""
        self._cmd_pub.publish(Twist())
        self._server.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the stairs behaviour node."""
    run(StairsBehaviourNode, args)


if __name__ == '__main__':
    main()
