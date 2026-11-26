"""
Curtain and terrain behaviour node (SPEC_MISSION_NAV.md 2.8, 2.9, 5.10).

PLAN_P5_MISSION_NAV.md tasks 3 and 6. One node, three actions, one at a
time; all publish on /cmd_vel/behaviour:

- /mission_nav/push_curtain: walk straight through a curtain (P5-D8);
- /mission_nav/cross_terrain: cross a terrain cell along a route in the
  terrain gait (P5-D3), requested through the locomotion manager's set_gait;
- /mission_nav/clear_lidar: with the lidar covered, pause SLAM and turn on
  the spot in alternating arcs until it sees again (P5-D10).

It also watches the scan for a covered lidar and publishes the verdict on
/mission_nav/lidar_covered (P5-D9); mission control decides what to do.
A control timer steps the ROS-free machines (core/straight_crossing.py,
core/lidar_cover.py) with the map pose from TF and the IMU pitch. Goals
wait on a future, so the executor keeps running. Every finish path ends
with a zero velocity.
"""

import math
from typing import Optional

from geometry_msgs.msg import Twist
from lite3_mission_nav_common.ros_params import (
    BOOL, declare_typed, DOUBLE, INTEGER, STRING)
from lite3_mission_nav_common.imu_guard import ImuGuard, imu_stamp_s
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.action import (
    ClearLidar, CrossTerrain, PushCurtain)
from lite3_mission_nav_interfaces.srv import SetGait
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionServer, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy)
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from slam_toolbox.srv import Pause
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from lite3_locomotion.core.lidar_cover import (
    AheadTracker, CoverDetector, front_share, nearest_ahead, REQ_PAUSE_SLAM,
    REQ_RESUME_SLAM, scan_share, ShakeOff, ShakeParams)
from lite3_locomotion.core.straight_crossing import (
    Inputs, REQ_CROSSING_GAIT, REQ_NORMAL_GAIT, StraightCrossing,
    StraightParams)

CMD_QOS_DEPTH = 1
SLAM_PAUSED_PARAM = 'paused_new_measurements'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
NO_POSE = 'no map pose'
BUSY = 'busy'


def _yaw_pitch(q):
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    return yaw, pitch


class CurtainBehaviourNode(Node):
    """Scripted crossings of curtains and terrain; covered-lidar turns."""

    def __init__(self) -> None:
        super().__init__('curtain_behaviour')
        p = self._params = declare_typed(self, {
            'push_curtain_action': STRING,
            'cross_terrain_action': STRING,
            'clear_lidar_action': STRING,
            'cmd_vel_topic': STRING,
            'imu_topic': STRING,
            'imu_norm_tol': DOUBLE,
            'imu_max_rate_rps': DOUBLE,
            'imu_max_gap_s': DOUBLE,
            'imu_confirm_samples': INTEGER,
            'scan_topic': STRING,
            'lidar_covered_topic': STRING,
            'set_gait_service': STRING,
            'slam_pause_enabled': BOOL,
            'slam_pause_service': STRING,
            'slam_param_service': STRING,
            'map_frame': STRING,
            'footprint_frame': STRING,
            'control_period_s': DOUBLE,
            'push_speed_mps': DOUBLE,
            'clear_distance_m': DOUBLE,
            'push_timeout_s': DOUBLE,
            'push_stall_s': DOUBLE,
            'push_backoff_m': DOUBLE,
            'curtain_terrain_gait': BOOL,
            'terrain_speed_mps': DOUBLE,
            'terrain_timeout_s': DOUBLE,
            'terrain_stall_s': DOUBLE,
            'terrain_max_pitch_rad': DOUBLE,
            'terrain_pitch_hold_s': DOUBLE,
            'terrain_gait_first': BOOL,
            'terrain_align_tol_m': DOUBLE,
            'terrain_tilt_on_rad': DOUBLE,
            'terrain_tilt_off_rad': DOUBLE,
            'terrain_extend_max_m': DOUBLE,
            'terrain_level_m': DOUBLE,
            'gait_retries': INTEGER,
            'gait_retry_s': DOUBLE,
            'heading_gain': DOUBLE,
            'max_turn_rps': DOUBLE,
            'go_max_turn_rps': DOUBLE,
            'turn_tol_rad': DOUBLE,
            'align_tol_m': DOUBLE,
            'align_gain': DOUBLE,
            'align_speed_mps': DOUBLE,
            'arrive_tol_m': DOUBLE,
            'turn_timeout_s': DOUBLE,
            'max_heading_error_rad': DOUBLE,
            'stall_progress_m': DOUBLE,
            'backoff_speed_mps': DOUBLE,
            'stop_hold_s': DOUBLE,
            'gait_settle_s': DOUBLE,
            'request_timeout_s': DOUBLE,
            'pose_timeout_s': DOUBLE,
            'cover_front_half_angle_rad': DOUBLE,
            'cover_share': DOUBLE,
            'cover_all_share': DOUBLE,
            'terrain_wall_front_m': DOUBLE,
            'terrain_wall_half_width_m': DOUBLE,
            'terrain_wall_near_m': DOUBLE,
            'terrain_wall_hold_s': DOUBLE,
            'terrain_wall_max_pitch_rad': DOUBLE,
            'clear_share': DOUBLE,
            'cover_hold_s': DOUBLE,
            'cover_publish_period_s': DOUBLE,
            'shake_arc_rad': DOUBLE,
            'shake_turn_rps': DOUBLE,
            'shake_timeout_s': DOUBLE,
        })
        if p['control_period_s'] <= 0.0 or p['cover_publish_period_s'] <= 0.0:
            raise ValueError('control_period_s and cover_publish_period_s '
                             'must be positive')
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._pitch = 0.0
        self._machine = None                # StraightCrossing or ShakeOff
        self._kind = ''                     # 'curtain', 'terrain', 'lidar'
        self._goal: Optional[ServerGoalHandle] = None
        self._done: Optional[Future] = None
        self._replies: dict = {}
        self._no_pose_since: Optional[float] = None
        self._share: Optional[float] = None
        self._detector = CoverDetector(p['cover_share'], p['clear_share'],
                                       p['cover_hold_s'],
                                       p['cover_all_share'])
        self._ahead: Optional[float] = None     # free distance ahead
        self._ahead_tracker: Optional[AheadTracker] = None
        self._cmd_pub = self.create_publisher(Twist, p['cmd_vel_topic'],
                                              CMD_QOS_DEPTH)
        self._covered_pub = self.create_publisher(
            Bool, p['lidar_covered_topic'], LATCHED)
        # The IMU arrives at about 200 Hz: subscribed only while a crossing
        # runs, to spare the robot's computer (history 2026-11-24, NUC load).
        self._imu_sub = None
        self._imu_guard = ImuGuard(
            self._params['imu_norm_tol'], self._params['imu_max_rate_rps'],
            self._params['imu_max_gap_s'], self._params['imu_confirm_samples'])
        self.create_subscription(LaserScan, p['scan_topic'], self._on_scan,
                                 qos_profile_sensor_data)
        self._gait = self.create_client(SetGait, p['set_gait_service'])
        self._slam_pause = self.create_client(Pause, p['slam_pause_service'])
        self._slam_param = self.create_client(GetParameters,
                                              p['slam_param_service'])
        accept = {'cancel_callback': lambda _: CancelResponse.ACCEPT}
        self._servers = [
            ActionServer(self, PushCurtain, p['push_curtain_action'],
                         self._execute_curtain, **accept),
            ActionServer(self, CrossTerrain, p['cross_terrain_action'],
                         self._execute_terrain, **accept),
            ActionServer(self, ClearLidar, p['clear_lidar_action'],
                         self._execute_lidar, **accept),
        ]
        self.create_timer(p['control_period_s'], self._tick)
        self.create_timer(p['cover_publish_period_s'], self._publish_covered)
        self._publish_covered()
        self.get_logger().info('curtain_behaviour ready (curtain, terrain, '
                               'covered lidar)')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # Inputs

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        if self._imu_guard.accept(imu_stamp_s(msg), (q.x, q.y, q.z, q.w)):
            self._pitch = _yaw_pitch(q)[1]

    def _on_scan(self, msg: LaserScan) -> None:
        p = self._params
        self._share = front_share(
            msg.ranges, msg.angle_min, msg.angle_increment,
            p['cover_front_half_angle_rad'], msg.range_min, msg.range_max)
        if self._ahead_tracker is None:
            self._ahead_tracker = AheadTracker(
                msg.range_min, msg.range_min + p['terrain_wall_near_m'])
        pose = self._pose()
        self._ahead = self._ahead_tracker.update(nearest_ahead(
            msg.ranges, msg.angle_min, msg.angle_increment,
            p['terrain_wall_half_width_m'], msg.range_min, msg.range_max),
            None if pose is None else pose[:2])
        was = self._detector.covered
        all_share = scan_share(msg.ranges, msg.range_min, msg.range_max)
        if self._detector.update(self._now(), self._share,
                                 all_share) != was:
            self.get_logger().warn(
                'lidar covered: no returns ahead or around' if not was
                else 'lidar clear again')
            self._publish_covered()

    def _publish_covered(self) -> None:
        self._covered_pub.publish(Bool(data=self._detector.covered))

    def _pose(self):
        """Return (x, y, yaw) of the robot in the map, or None."""
        p = self._params
        try:
            tf = self._tf_buffer.lookup_transform(
                p['map_frame'], p['footprint_frame'], Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return t.x, t.y, _yaw_pitch(tf.transform.rotation)[0]

    def _straight_params(self, speed: float, timeout_s: float,
                         stall_s: float, backoff_m: float, max_pitch: float,
                         use_gait: bool,
                         return_gait: bool = True,
                         wall_front_m: float = 0.0,
                         terrain: bool = False) -> StraightParams:
        p = self._params
        # The terrain crossing: gait first, a loose line-up, and the terrain
        # gait kept until the robot is down from the tile (owner, 26 Nov).
        extra = {} if not terrain else {
            'gait_first': p['terrain_gait_first'],
            'tilt_on_rad': p['terrain_tilt_on_rad'],
            'tilt_off_rad': p['terrain_tilt_off_rad'],
            'extend_max_m': p['terrain_extend_max_m'],
            'level_m': p['terrain_level_m']}
        return StraightParams(
            **extra,
            speed_mps=speed, heading_gain=p['heading_gain'],
            max_turn_rps=p['max_turn_rps'],
            go_max_turn_rps=p['go_max_turn_rps'],
            turn_tol_rad=p['turn_tol_rad'],
            align_tol_m=p['terrain_align_tol_m'] if terrain
            else p['align_tol_m'],
            align_gain=p['align_gain'],
            align_speed_mps=p['align_speed_mps'],
            arrive_tol_m=p['arrive_tol_m'],
            turn_timeout_s=p['turn_timeout_s'], timeout_s=timeout_s,
            max_heading_error_rad=p['max_heading_error_rad'],
            max_pitch_rad=max_pitch, stall_s=stall_s,
            stall_progress_m=p['stall_progress_m'], backoff_m=backoff_m,
            backoff_speed_mps=p['backoff_speed_mps'],
            stop_hold_s=p['stop_hold_s'], gait_settle_s=p['gait_settle_s'],
            request_timeout_s=p['request_timeout_s'], use_gait=use_gait,
            return_gait=return_gait, pitch_hold_s=p['terrain_pitch_hold_s'],
            gait_retries=p['gait_retries'], gait_retry_s=p['gait_retry_s'],
            wall_front_m=wall_front_m, wall_hold_s=p['terrain_wall_hold_s'],
            wall_max_pitch_rad=p['terrain_wall_max_pitch_rad'])

    # Goals

    def _begin(self, goal: ServerGoalHandle, kind: str, machine) -> Future:
        self._goal, self._kind, self._machine = goal, kind, machine
        self._replies = {}
        self._pitch = 0.0
        if kind != 'lidar':
            self._imu_sub = self.create_subscription(
                Imu, self._params['imu_topic'], self._on_imu,
                qos_profile_sensor_data)
        self._no_pose_since = None
        self._done = Future()
        self.get_logger().info(f'{kind} behaviour started')
        return self._done

    async def _execute_curtain(self, goal: ServerGoalHandle
                               ) -> PushCurtain.Result:
        p = self._params
        if self._machine is not None:
            goal.abort()
            return PushCurtain.Result(success=False, error=BUSY)
        pose = goal.request.start_pose.pose
        yaw = _yaw_pitch(pose.orientation)[0]
        dist = goal.request.push_distance_m
        if dist <= 0.0:
            dist = p['clear_distance_m']
        start = (pose.position.x, pose.position.y)
        end = (start[0] + dist * math.cos(yaw),
               start[1] + dist * math.sin(yaw))
        # A terrain cell is assumed behind the curtain (owner, 2026-11-25):
        # the push is then walked in the terrain gait at the terrain speed
        # and ends inside that cell, still in the terrain gait.
        terrain = p['curtain_terrain_gait']
        machine = StraightCrossing(
            self._straight_params(
                p['terrain_speed_mps'] if terrain else p['push_speed_mps'],
                p['push_timeout_s'], p['push_stall_s'], p['push_backoff_m'],
                p['terrain_max_pitch_rad'] if terrain else math.inf,
                terrain, return_gait=False),
            [start, end], self._now())
        return await self._begin(goal, 'curtain', machine)

    async def _execute_terrain(self, goal: ServerGoalHandle
                               ) -> CrossTerrain.Result:
        p = self._params
        if self._machine is not None:
            goal.abort()
            return CrossTerrain.Result(success=False, error=BUSY)
        route = [(ps.pose.position.x, ps.pose.position.y)
                 for ps in goal.request.route]
        try:
            machine = StraightCrossing(
                self._straight_params(
                    p['terrain_speed_mps'], p['terrain_timeout_s'],
                    p['terrain_stall_s'], 0.0, p['terrain_max_pitch_rad'],
                    True, wall_front_m=p['terrain_wall_front_m'],
                    terrain=True),
                route, self._now())
        except ValueError as e:
            goal.abort()
            return CrossTerrain.Result(success=False, error=str(e))
        return await self._begin(goal, 'terrain', machine)

    async def _execute_lidar(self, goal: ServerGoalHandle
                             ) -> ClearLidar.Result:
        p = self._params
        if self._machine is not None:
            goal.abort()
            return ClearLidar.Result(success=False, error=BUSY)
        pose = self._pose()
        if pose is None:
            goal.abort()
            return ClearLidar.Result(success=False, error=NO_POSE)
        req = goal.request
        machine = ShakeOff(ShakeParams(
            arc_rad=req.arc_rad if req.arc_rad > 0.0 else p['shake_arc_rad'],
            turn_rps=p['shake_turn_rps'], turn_tol_rad=p['turn_tol_rad'],
            timeout_s=req.timeout_s if req.timeout_s > 0.0
            else p['shake_timeout_s'],
            request_timeout_s=p['request_timeout_s']), pose[2], self._now())
        return await self._begin(goal, 'lidar', machine)

    def _result(self, success: bool, error: str):
        if self._kind == 'curtain':
            return PushCurtain.Result(success=success, error=error)
        if self._kind == 'terrain':
            return CrossTerrain.Result(success=success, error=error,
                                       engaged=self._machine.engaged)
        return ClearLidar.Result(success=success, error=error)

    def _finish(self, success: bool, error: str,
                canceled: bool = False) -> None:
        self._cmd_pub.publish(Twist())
        result = self._result(success, error)
        if canceled:
            self._goal.canceled()
        elif success:
            self._goal.succeed()
        else:
            self._goal.abort()
        pose = self._pose()
        where = '' if success or pose is None else (
            f' at map ({pose[0]:.2f}, {pose[1]:.2f}), heading '
            f'{math.degrees(pose[2]):.0f} deg, free ahead '
            f'{"unknown" if self._ahead is None else f"{self._ahead:.2f} m"}')
        m = self._machine
        if getattr(m, 'extended_m', 0.0) > 0.05:
            where += f'; walked {m.extended_m:.2f} m past the end of the ' \
                'route until down from the tile'
        if getattr(m, 'kept_gait', False):
            where += '; still up at the limit: terrain gait kept (in doubt)'
        self.get_logger().info(
            f'{self._kind} behaviour {"done" if success else "ended"}: '
            f'{error or "success"}{where}')
        self._machine = None
        if self._imu_sub is not None:
            self.destroy_subscription(self._imu_sub)
            self._imu_sub = None
        self._done.set_result(result)

    def _tick(self) -> None:
        m = self._machine
        if m is None:
            return
        if self._goal.is_cancel_requested:
            self._finish(False, 'canceled', canceled=True)
            return
        t = self._now()
        pose = self._pose()
        if pose is None:
            # Stand still without a pose; give up if it stays away.
            self._cmd_pub.publish(Twist())
            if self._no_pose_since is None:
                self._no_pose_since = t
            elif t - self._no_pose_since > self._params['pose_timeout_s']:
                self._finish(False, NO_POSE)
            return
        self._no_pose_since = None
        replies, self._replies = self._replies, {}
        tw = Twist()
        if self._kind == 'lidar':
            out = m.step(t, pose[2], self._detector.covered, replies)
            tw.angular.z = out.wz
            self._goal.publish_feedback(ClearLidar.Feedback(
                front_share=float(self._share or 0.0)))
        else:
            out = m.step(Inputs(t, pose[0], pose[1], pose[2], self._pitch,
                                replies, self._ahead))
            tw.linear.x, tw.linear.y, tw.angular.z = out.vx, out.vy, out.wz
            if self._kind == 'curtain':
                self._goal.publish_feedback(PushCurtain.Feedback(
                    distance_pushed_m=float(out.progress_m)))
            else:
                self._goal.publish_feedback(CrossTerrain.Feedback(
                    stage=out.stage, progress_m=float(out.progress_m)))
        self._cmd_pub.publish(tw)
        for req in out.requests:
            self._start_request(req)
        if out.finished:
            self._finish(out.success, out.error)

    # Requests

    def _reply(self, name: str, ok: bool, error: str = '') -> None:
        self._replies[name] = (ok, error)

    def _start_request(self, name: str) -> None:
        if name in (REQ_CROSSING_GAIT, REQ_NORMAL_GAIT):
            gait = SetGait.Request.GAIT_TERRAIN \
                if name == REQ_CROSSING_GAIT else SetGait.Request.GAIT_NORMAL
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
        # As in stairs_behaviour: slam_toolbox's pause service toggles and
        # its response is not the new state, so the parameter is read first
        # (spec 2.7).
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
        self._slam_pause.call_async(Pause.Request()).add_done_callback(
            lambda f: self._reply(name, f.result() is not None,
                                  '' if f.result() is not None
                                  else 'pause call failed'))

    def destroy_node(self) -> None:
        """Stop the robot, destroy the action servers, then the node."""
        self._cmd_pub.publish(Twist())
        for server in self._servers:
            server.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the curtain and terrain behaviour node."""
    run(CurtainBehaviourNode, args)


if __name__ == '__main__':
    main()
