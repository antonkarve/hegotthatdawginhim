"""
Mission control node (SPEC_MISSION_NAV.md 5.1; PLAN_P3_MISSION_NAV.md task 8).

Runs the state machine (core/state_machine.py), sets the twist_mux pause lock
in PAUSED, and is the only Nav2 client (P3-D2): while EXPLORING it asks the
exploration node for the next goal and sends it to Nav2; it accepts or
declines attention requests (core/attention.py) and drives accepted detours
(APPROACHING). Hints are stored and logged (core/hints.py); acting on them
is P4/P5. When only the final cell is left it drives there (FINISHING) and
stops in it. When nothing else can be reached and stairs are known it drives
to the line-up point before them and runs the stairs behaviour with the
crossing direction (ON_STAIRS), one way only. Terrain cells and curtains are
crossed the same way, by their own behaviours (ON_TERRAIN, PUSHING_CURTAIN;
PLAN_P5_MISSION_NAV.md): a curtain only on a hint under curtain_hint_max_age_s
old. If the lidar is reported covered while exploring, the goal is dropped and
the robot turns in arcs until it sees again. At each start the run's ordinary
gait is requested. With terrain_drive_through, terrain cells are driven
through by Nav2 like any other cell and this node switches the gait
(core/terrain_gait.py): the Nav2 goal is cancelled, the robot stands, the
gait is requested and the same goal is sent again. The manual service hands
the robot
to the operator (MANUAL: lock set, locomotion output off); start resumes.
The first accepted start of the run is also announced once on the mission
start topic (latched), so perception knows when to begin reporting.
"""

import math
from typing import Optional, Set

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lite3_interfaces.msg import AttentionRequest, Hint, MissionState, Report
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.imu_guard import ImuGuard, imu_stamp_s
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.action import (
    ClearLidar, CrossStairs, CrossTerrain, PushCurtain)
from lite3_mission_nav_interfaces.srv import NextGoal, SetGait
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Header, Int32MultiArray
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

from lite3_mission.core.attention import (
    ACCEPT, AttentionParams, AttentionPolicy, CANCEL_ACTIVE, Request)
from lite3_mission.core.cells import load_cell_pitch
from lite3_mission.core.frames import quat_from_rpy, rpy_from_quat
from lite3_mission.core.grid import Grid, GridThresholds
from lite3_mission.core.hints import Hint as PlainHint
from lite3_mission.core.hints import HintStore
from lite3_mission.core.state_machine import Event, MissionStateMachine
from lite3_mission.core.states import ContractState
from lite3_mission.core.terrain_gait import (
    choose_gait, clear_of, GaitParams, GaitView, props_area_m2, TERRAIN
    as TERRAIN_GAIT, terrain_ahead, TiltTrack)
from lite3_mission.nodes.tf_util import lookup_2d

PAUSE_QOS_DEPTH = 1
EXPLORE, DETOUR, FACE = 'explore', 'detour', 'face'
FINAL = 'final'
FINAL_FACE = 'final_face'       # the turn to face the final cell's opening
STAIRS_APPROACH, STAIRS_CROSS = 'stairs_approach', 'stairs_cross'
STAIRS_PURPOSES = (STAIRS_APPROACH, STAIRS_CROSS)
TERRAIN_APPROACH, TERRAIN_CROSS = 'terrain_approach', 'terrain_cross'
CURTAIN_APPROACH, CURTAIN_PUSH = 'curtain_approach', 'curtain_push'
DOOR_PURPOSES = (TERRAIN_APPROACH, TERRAIN_CROSS, CURTAIN_APPROACH,
                 CURTAIN_PUSH)
CLEAR_LIDAR = 'clear_lidar'
# Goals whose result message says whether the behaviour succeeded.
BEHAVIOUR_PURPOSES = (STAIRS_CROSS, TERRAIN_CROSS, CURTAIN_PUSH, CLEAR_LIDAR)
# Nav2 goals that are dropped when the lidar is reported covered.
NAV_PURPOSES = (EXPLORE, FINAL, STAIRS_APPROACH, TERRAIN_APPROACH,
                CURTAIN_APPROACH)
TERRAIN, CURTAIN = 'terrain', 'curtain'
# Stairs refusals that say nothing about the side approached: not reported
# to exploration as a failure of that side.
STAIRS_SENSOR_ERRORS = ('no ToF data', 'no scan to confirm the step')
DETOUR_PURPOSES = (DETOUR, FACE)
# Nav2 goals during which the gait may be switched (cancelled and sent again).
GAIT_NAV_PURPOSES = (EXPLORE, FINAL, DETOUR, STAIRS_APPROACH,
                     CURTAIN_APPROACH)
ERR_NOT_STOPPED = 'not_stopped'     # the manager's refusal while moving (C4)
PLAN_MAX_POINTS = 200


def _seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class MissionControlNode(Node):
    """Decision-maker of the mission_nav section."""

    def __init__(self) -> None:
        super().__init__('mission_control')
        p = self._params = declare_typed(self, {
            'mission_state_topic': STRING,
            'mission_start_topic': STRING,
            'pause_topic': STRING,
            'hints_topic': STRING,
            'attention_topic': STRING,
            'reports_topic': STRING,
            'map_topic': STRING,
            'cross_stairs_action': STRING,
            'push_curtain_action': STRING,
            'cross_terrain_action': STRING,
            'clear_lidar_action': STRING,
            'lidar_covered_topic': STRING,
            'curtain_wait_s': DOUBLE,
            'door_at_m': DOUBLE,
            'stairs_at_m': DOUBLE,
            'terrain_at_m': DOUBLE,
            'terrain_fail_pauses': BOOL,
            'terrain_drive_through': BOOL,
            'terrain_gait_whole_run': BOOL,
            'hi_step_service': STRING,
            'detour_explored_cells': BOOL,
            'detour_explored_radius_m': DOUBLE,
            'curtain_fresh_hint_required': BOOL,
            'terrain_cells_topic': STRING,
            'imu_topic': STRING,
            'imu_norm_tol': DOUBLE,
            'imu_max_rate_rps': DOUBLE,
            'imu_max_gap_s': DOUBLE,
            'imu_confirm_samples': INTEGER,
            'plan_topic': STRING,
            'free_max': INTEGER,
            'occupied_min': INTEGER,
            'terrain_ahead_m': DOUBLE,
            'terrain_clear_m': DOUBLE,
            'terrain_level_m': DOUBLE,
            'terrain_tilt_on_rad': DOUBLE,
            'terrain_tilt_off_rad': DOUBLE,
            'terrain_flat_reset_m': DOUBLE,
            'terrain_props_inset_m': DOUBLE,
            'terrain_props_min_m2': DOUBLE,
            'gait_stop_hold_s': DOUBLE,
            'gait_settle_s': DOUBLE,
            'gait_retries': INTEGER,
            'gait_retry_s': DOUBLE,
            'gait_request_timeout_s': DOUBLE,
            'auto_retry_max': INTEGER,
            'auto_retry_wait_s': DOUBLE,
            'start_gait_enabled': BOOL,
            'start_gait_settle_s': DOUBLE,
            'set_gait_service': STRING,
            'start_service': STRING,
            'stop_service': STRING,
            'manual_service': STRING,
            'finish_service': STRING,
            'launch_align_service': STRING,
            'launch_align_on_arrival': BOOL,
            'next_goal_service': STRING,
            'navigate_action': STRING,
            'nav2_manage_service': STRING,
            'nav2_startup_retry_s': DOUBLE,
            'nav2_settle_s': DOUBLE,
            'nav2_manage_timeout_s': DOUBLE,
            'map_frame': STRING,
            'footprint_frame': STRING,
            'arena_frame': STRING,
            'arena_yaml_path': STRING,
            'pause_publish_rate_hz': DOUBLE,
            'loop_period_s': DOUBLE,
            'goal_timeout_s': DOUBLE,
            'next_goal_wait_s': DOUBLE,
            'next_goal_timeout_s': DOUBLE,
            'detour_max_s': DOUBLE,
            'detour_budget_fraction': DOUBLE,
            'expected_run_s': DOUBLE,
            'detour_path_factor': DOUBLE,
            'nominal_speed_mps': DOUBLE,
            'approach_distance_m': DOUBLE,
            'spin_action': STRING,
            'face_tolerance_rad': DOUBLE,
            'face_time_allowance_s': DOUBLE,
            'final_face_wait_s': DOUBLE,
            'curtain_hint_max_age_s': DOUBLE,
        })
        if p['pause_publish_rate_hz'] <= 0.0 or p['loop_period_s'] <= 0.0:
            raise ValueError('pause_publish_rate_hz and loop_period_s > 0')
        if not p['arena_yaml_path']:
            raise ValueError('arena_yaml_path is empty (set by the launch)')
        pitch = load_cell_pitch(p['arena_yaml_path'])

        self._sm = MissionStateMachine()
        self._attention = AttentionPolicy(AttentionParams(
            p['detour_max_s'], p['detour_budget_fraction'],
            p['expected_run_s'], p['detour_path_factor'],
            p['nominal_speed_mps'], p['approach_distance_m'], pitch))
        self._hints = HintStore(p['curtain_hint_max_age_s'])
        self._pitch = pitch

        # Nav2 goal bookkeeping: one goal at a time, tagged with a sequence
        # number so callbacks of cancelled goals are ignored.
        self._seq = 0
        self._goal_handle = None
        self._goal_purpose: Optional[str] = None
        # Goals replaced by a newer goal: Nav2 preempts them, so they must
        # not be cancelled (a cancel while a newer goal is pending makes
        # nav2_util's SimpleActionServer abort both, terminate_all).
        self._preempted: Set[int] = set()
        self._goal_sent_s = 0.0
        self._pending_next_goal = False
        # Service calls in flight, kept so a timed-out call can be dropped
        # and its late reply ignored (AGENTS.md 9: every call has a timeout).
        self._next_goal_future = None
        self._next_goal_sent_s = 0.0
        self._nav2_future = None
        self._nav2_call_s = 0.0
        self._last_outcome = NextGoal.Request.OUTCOME_NONE
        # Exploration ended short (cells seen but not reached): the next
        # start asks exploration to retry the cells it wrote off, once
        # (owner, 2026-11-26; run4, run7).
        self._ended_short = False
        # Automatic retries after exploration ended short (owner,
        # 2026-11-26): as many as auto_retry_max in a row; a goal reached in
        # between gives them all back.
        self._auto_retries = 0
        self._wait_since_s: Optional[float] = None
        self._nav2_state = 'down'   # down, starting, up, resetting
        self._nav2_tried_s = -1e9
        self._nav2_seen_s: Optional[float] = None   # manager first visible

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._state_pub = self.create_publisher(
            MissionState, p['mission_state_topic'],
            contract_qos.MISSION_STATE)
        self._pause_pub = self.create_publisher(
            Bool, p['pause_topic'], PAUSE_QOS_DEPTH)
        self._start_pub = self.create_publisher(
            Header, p['mission_start_topic'], contract_qos.LATCHED)
        self._mission_started = False
        self._hints_sub = self.create_subscription(
            Hint, p['hints_topic'], self._on_hint, contract_qos.HINTS)
        self._attention_sub = self.create_subscription(
            AttentionRequest, p['attention_topic'], self._on_attention,
            contract_qos.ATTENTION)
        self._reports_sub = self.create_subscription(
            Report, p['reports_topic'], self._on_report,
            contract_qos.REPORTS)
        self._map_sub = self.create_subscription(
            OccupancyGrid, p['map_topic'], self._on_map,
            contract_qos.LATCHED)
        self._cross_stairs = ActionClient(
            self, CrossStairs, p['cross_stairs_action'])
        self._push_curtain = ActionClient(
            self, PushCurtain, p['push_curtain_action'])
        self._cross_terrain = ActionClient(
            self, CrossTerrain, p['cross_terrain_action'])
        self._clear_lidar = ActionClient(
            self, ClearLidar, p['clear_lidar_action'])
        self._lidar_covered = False
        self._covered_sub = self.create_subscription(
            Bool, p['lidar_covered_topic'], self._on_lidar_covered,
            contract_qos.LATCHED)
        self._set_gait = self.create_client(SetGait, p['set_gait_service'])
        self._nav = ActionClient(self, NavigateToPose, p['navigate_action'])
        # Nav2's goal checker ignores heading (exploration goals), so an
        # APPROACH detour to a point ends with a turn on the spot to face it.
        self._spin = ActionClient(self, Spin, p['spin_action'])
        self._face_yaw: Optional[float] = None     # map-frame yaw to face
        # In the final cell, until this time: asking exploration which way
        # the opening is, to face it before the lock is set.
        self._final_face_until: Optional[float] = None
        self._next_goal = self.create_client(
            NextGoal, p['next_goal_service'])
        self._nav2_manage = self.create_client(
            ManageLifecycleNodes, p['nav2_manage_service'])
        self._start_srv = self.create_service(
            Trigger, p['start_service'], self._on_start)
        self._stop_srv = self.create_service(
            Trigger, p['stop_service'], self._on_stop)
        self._manual_srv = self.create_service(
            Trigger, p['manual_service'], self._on_manual)
        self._finish_srv = self.create_service(
            Trigger, p['finish_service'], self._on_finish)
        self._launch_align_srv = self.create_service(
            Trigger, p['launch_align_service'], self._on_launch_align)
        # The whole run in the terrain gait: from the launch, or switched by
        # the operator while the stack runs (rr hi-step on|off).
        self._whole_run = bool(p['terrain_gait_whole_run'])
        self._hi_step_srv = self.create_service(
            SetBool, p['hi_step_service'], self._on_hi_step)
        # Stairs being approached or crossed: (cell, line-up pose, heading).
        self._stairs = None
        self._stairs_engaged = False
        self._stairs_refused = False    # refused before the gait switch
        # Terrain cell or curtain being approached or crossed:
        # (TERRAIN or CURTAIN, cell, route as poses).
        self._door = None
        self._door_engaged = False
        self._curtain_wait_until: Optional[float] = None
        # No goal before this time: the gait requested at the start settles.
        self._hold_until = 0.0
        # Terrain cells driven through (terrain_drive_through): the gait as
        # last requested, the tilt, Nav2's plan and a gait change under way.
        self._terrain_cells = frozenset()
        self._in_terrain_gait = False
        self._start_gait_terrain = False
        self._tilt = 0.0                # largest tilt since the last loop
        self._tilt_track = TiltTrack(
            p['terrain_tilt_on_rad'], p['terrain_tilt_off_rad'],
            p['terrain_flat_reset_m'])
        self._gait_params = GaitParams(
            pitch, p['terrain_ahead_m'], p['terrain_clear_m'],
            p['terrain_level_m'], p['terrain_props_min_m2'])
        self._nav_goal = None           # (pose, purpose) of the Nav2 goal
        self._plan = None               # its plan: map points
        self._map_msg = None
        self._gait_change = None        # dict, see _begin_gait_change
        self._gait_note = ''            # why the terrain gait stays, logged
        # Cells the robot has stood in the middle of: no detour goes back
        # to one (detour_explored_cells false).
        self._explored = set()
        # The IMU is read only once a terrain cell is known, to spare the
        # robot's computer (history 2026-11-24, NUC load).
        self._imu_sub = None
        self._imu_guard = ImuGuard(
            p['imu_norm_tol'], p['imu_max_rate_rps'], p['imu_max_gap_s'],
            p['imu_confirm_samples'])
        if p['terrain_drive_through']:
            self._terrain_sub = self.create_subscription(
                Int32MultiArray, p['terrain_cells_topic'],
                self._on_terrain_cells, contract_qos.LATCHED)
            self._plan_sub = self.create_subscription(
                Path, p['plan_topic'], self._on_plan, 1)

        self._publish_state()
        self._pause_timer = self.create_timer(
            1.0 / p['pause_publish_rate_hz'], self._publish_pause)
        self._publish_pause()
        self._loop_timer = self.create_timer(p['loop_period_s'], self._loop)
        self.get_logger().info('mission_control started (PAUSED)')

    # State and lock

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _event(self, event: Event, why: str = '') -> None:
        new = self._sm.handle(event)
        if new is None:
            return
        self._publish_state()
        self._publish_pause()
        if why:
            self.get_logger().info(f'{event.value}: {why}')

    def _publish_state(self) -> None:
        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = int(self._sm.state)
        self._state_pub.publish(msg)
        self.get_logger().info(f'mission state: {self._sm.state.name}')

    def _publish_pause(self) -> None:
        self._pause_pub.publish(Bool(data=self._sm.locked))

    # Services

    def _on_start(self, request: Trigger.Request,
                  response: Trigger.Response) -> Trigger.Response:
        p = self._params
        if self._sm.state not in (ContractState.PAUSED,
                                  ContractState.MANUAL):
            response.message = f'not paused ({self._sm.state.name})'
        elif lookup_2d(self._tf_buffer, p['map_frame'],
                       p['arena_frame']) is None:
            response.message = 'arena frame not published yet'
        elif self._nav2_state != 'up' or not self._nav.server_is_ready():
            response.message = 'Nav2 not active yet'
        elif not self._next_goal.service_is_ready():
            response.message = 'exploration next_goal not available'
        else:
            # A refusal at the stairs is still reported when the run goes
            # on, so that exploration gives that side up.
            self._last_outcome = NextGoal.Request.OUTCOME_FAILED \
                if self._stairs_refused else NextGoal.Request.OUTCOME_NONE
            self._stairs_refused = False
            if self._ended_short:
                self._ended_short = False
                self._last_outcome = NextGoal.Request.OUTCOME_RETRY
                self.get_logger().info(
                    'start after exploration ended short: retrying the '
                    'cells written off')
            self._wait_since_s = None
            self._auto_retries = 0
            self._event(Event.START, 'start service')
            self._announce_start()
            self._request_start_gait()
            response.success = True
            response.message = 'exploring'
            return response
        self.get_logger().warn(f'start refused: {response.message}')
        return response

    def _announce_start(self) -> None:
        """Publish the mission start once; a restart after a stop does not."""
        if self._mission_started:
            return
        self._mission_started = True
        msg = Header()
        msg.stamp = self.get_clock().now().to_msg()
        self._start_pub.publish(msg)
        self.get_logger().info('mission start announced')

    def _request_start_gait(self) -> None:
        """Ask for the run's ordinary gait and give it time (P5-D7)."""
        p = self._params
        if not p['start_gait_enabled'] or \
                not self._set_gait.service_is_ready():
            return
        self._hold_until = self._now() + p['start_gait_settle_s']
        # A start on or beside a tile (after a stop there) keeps the
        # terrain gait.
        robot = self._robot_in_arena()
        self._start_gait_terrain = self._whole_run or (
            p['terrain_drive_through'] and (
                self._tilt_track.up or (robot is not None and not clear_of(
                    robot[0], robot[1], self._terrain_cells, self._pitch,
                    p['terrain_clear_m']))))
        fut = self._set_gait.call_async(SetGait.Request(
            gait=SetGait.Request.GAIT_TERRAIN if self._start_gait_terrain
            else SetGait.Request.GAIT_NORMAL))
        fut.add_done_callback(self._on_start_gait)

    def _on_start_gait(self, future) -> None:
        res = future.result()
        self._in_terrain_gait = self._start_gait_terrain
        if res is not None and res.success:
            self.get_logger().info(
                'terrain gait requested at the start (the whole run in it)'
                if self._whole_run else
                'terrain gait requested at the start (on or beside a '
                'terrain cell)' if self._start_gait_terrain else
                'ordinary gait requested at the start')
            return
        # Without robot output there is no gait to set: carry on at once.
        self._hold_until = 0.0
        self.get_logger().info(
            'ordinary gait not set at the start: '
            f'{"no response" if res is None else res.error}')

    def _on_stop(self, request: Trigger.Request,
                 response: Trigger.Response) -> Trigger.Response:
        # A stop (or a remote stand/sit followed by rr stop) aborts any
        # stairs, terrain or curtain sequence: the next start explores from
        # wherever the robot stands, with nothing carried over (overnight
        # plan L3). A refusal at the stairs before the gait switch is kept,
        # so exploration still gives that side up.
        if self._sm.state != ContractState.PAUSED and \
                self._stairs is not None:
            self.get_logger().info(
                f'stop: stairs sequence for cell {self._stairs[0]} '
                'abandoned')
        self._stairs = None
        self._stairs_engaged = False
        self._door = None
        self._door_engaged = False
        self._curtain_wait_until = None
        self._final_face_until = None
        self._gait_change = None
        self._cancel_goal()
        self._attention.end_active(self._now())
        self._event(Event.STOP, 'stop service')
        response.success = True
        response.message = 'paused'
        return response

    def _on_manual(self, request: Trigger.Request,
                   response: Trigger.Response) -> Trigger.Response:
        """Hand the robot to the operator (a declared manual intervention)."""
        self._cancel_goal()
        self._attention.end_active(self._now())
        self._stairs = None
        self._door = None
        self._curtain_wait_until = None
        self._final_face_until = None
        self._gait_change = None
        self._event(Event.MANUAL, 'manual service')
        response.success = True
        response.message = 'manual: output off; call start to resume'
        return response

    def _on_finish(self, request: Trigger.Request,
                   response: Trigger.Response) -> Trigger.Response:
        """End the run where the robot stands (rule 3); not mid-crossing."""
        state = self._sm.state
        if state == ContractState.FINISHING and self._sm.finished:
            response.success = True
            response.message = 'already finished'
            return response
        if not self._sm.finish():
            response.message = f'not allowed in {state.name}'
            self.get_logger().warn(f'finish refused: {response.message}')
            return response
        # The goal is abandoned without an outcome: the run is over.
        self._gait_change = None
        self._cancel_goal()
        self._attention.end_active(self._now())
        dropped = self._attention.drop_queued()
        self._stairs = None
        self._stairs_engaged = False
        self._door = None
        self._door_engaged = False
        self._curtain_wait_until = None
        self._final_face_until = None
        self._publish_state()
        self._publish_pause()
        self.get_logger().info(
            f'finish service: run ended where the robot stands (from '
            f'{state.name}; {dropped} queued detours dropped)')
        response.success = True
        response.message = 'finished: stopped, lock set'
        return response

    def _on_hi_step(self, request: SetBool.Request,
                    response: SetBool.Response) -> SetBool.Response:
        """Switch the whole run in the terrain gait on or off."""
        self._whole_run = bool(request.data)
        self.get_logger().info(
            'whole run in the terrain gait: '
            f'{"on" if self._whole_run else "off"} (operator); the gait '
            'changes at the next goal or start')
        response.success = True
        response.message = 'on' if self._whole_run else 'off'
        return response

    def _on_launch_align(self, request: Trigger.Request,
                         response: Trigger.Response) -> Trigger.Response:
        """Hand over to launch_seq (SPEC 7.3, manual entry)."""
        state = self._sm.state
        if state == ContractState.LAUNCH_ALIGN:
            response.success = True
            response.message = 'already in LAUNCH_ALIGN'
            return response
        self._event(Event.LAUNCH_ALIGN, 'launch_align service')
        if self._sm.state != ContractState.LAUNCH_ALIGN:
            response.message = (
                'not stopped in the final cell yet' if
                state == ContractState.FINISHING else
                f'not allowed in {state.name}')
            self.get_logger().warn(
                f'launch_align refused: {response.message}')
            return response
        response.success = True
        response.message = 'LAUNCH_ALIGN: launch_seq has the yaw'
        return response

    # Main loop

    def _loop(self) -> None:
        now = self._now()
        self._check_nav2_timeout(now)
        self._start_nav2(now)
        self._check_next_goal_timeout(now)
        self._note_tilt()
        self._note_explored()
        if not self._sm.driving:
            return
        if self._gait_step(now):
            return
        if self._goal_purpose is not None:
            overrun = self._attention.active_overrun(now) \
                if self._goal_purpose in DETOUR_PURPOSES else ''
            if now - self._goal_sent_s > self._params['goal_timeout_s']:
                self.get_logger().warn(
                    f'{self._goal_purpose} goal timed out after '
                    f'{self._params["goal_timeout_s"]:.0f} s')
                self._end_goal(self._goal_purpose)
            elif self._goal_purpose in DETOUR_PURPOSES and \
                    self._attention.active_expired(now):
                self.get_logger().info('detour request expired')
                self._end_goal(DETOUR)
            elif overrun:
                self.get_logger().info(f'detour ended: {overrun}')
                self._end_goal(DETOUR)
            elif self._lidar_covered and self._goal_purpose in NAV_PURPOSES:
                self._start_clear_lidar()
            return
        if self._curtain_wait_until is not None:
            self._curtain_wait(now)
            return
        if self._final_face_until is not None:
            # Standing in the final cell: ask until exploration has a map
            # newer than the arrival, then turn; not for ever.
            if now > self._final_face_until:
                self._finish_in_final('opening not known: not turned')
            elif not self._pending_next_goal:
                self._request_next_goal()
            return
        if self._lidar_covered and self._sm.state in (
                ContractState.EXPLORING, ContractState.FINISHING):
            self._start_clear_lidar()
            return
        if self._sm.state == ContractState.EXPLORING and \
                not self._pending_next_goal and now >= self._hold_until:
            self._request_next_goal()

    # Nav2 start-up

    def _start_nav2(self, now: float) -> None:
        p = self._params
        if self._nav2_state != 'down' or \
                now - self._nav2_tried_s < p['nav2_startup_retry_s']:
            return
        if lookup_2d(self._tf_buffer, p['map_frame'],
                     p['arena_frame']) is None:
            return
        if not self._nav2_manage.service_is_ready():
            self._nav2_seen_s = None
            return
        # The lifecycle manager must have been visible for a while: its own
        # service clients are still being discovered by the Nav2 nodes when
        # it starts, and a start-up sent then loses the first reply, after
        # which the manager waits for ever (seen 2026-11-25).
        if self._nav2_seen_s is None:
            self._nav2_seen_s = now
        if now - self._nav2_seen_s < p['nav2_settle_s']:
            return
        self._nav2_tried_s = now
        self.get_logger().info('starting Nav2')
        self._call_nav2(ManageLifecycleNodes.Request.STARTUP, 'starting',
                        self._on_nav2_started)

    def _call_nav2(self, command: int, state: str, callback) -> None:
        req = ManageLifecycleNodes.Request()
        req.command = command
        self._nav2_state = state
        self._nav2_call_s = self._now()
        future = self._nav2_manage.call_async(req)
        self._nav2_future = future
        future.add_done_callback(callback)

    def _nav2_reset(self) -> None:
        # Some nodes may be active: reset all before the next try.
        self._call_nav2(ManageLifecycleNodes.Request.RESET, 'resetting',
                        self._on_nav2_reset)

    def _check_nav2_timeout(self, now: float) -> None:
        """
        Warn while a Nav2 start-up or reset call has no reply.

        The call is not abandoned: a start-up may wait long for TF while
        SLAM warms up, and a reset sent while the lifecycle manager is still
        busy with it leaves Nav2 down (seen in simulation, 2026-11-22). Start
        stays refused ("Nav2 not active yet") until the reply comes.
        """
        if self._nav2_state not in ('starting', 'resetting') or \
                now - self._nav2_call_s <= self._params['nav2_manage_timeout_s']:
            return
        self.get_logger().warn(
            f'Nav2 {self._nav2_state[:-3]} has no reply after '
            f'{now - self._nav2_call_s:.0f} s; still waiting',
            throttle_duration_sec=self._params['nav2_manage_timeout_s'])

    def _on_nav2_started(self, future) -> None:
        if future is not self._nav2_future:
            return                          # timed out and replaced
        self._nav2_future = None
        res = future.result()
        if res is not None and res.success:
            self._nav2_state = 'up'
            self.get_logger().info('Nav2 active')
        else:
            self.get_logger().warn('Nav2 start-up failed; resetting')
            self._nav2_reset()

    def _on_nav2_reset(self, future) -> None:
        if future is not self._nav2_future:
            return
        self._nav2_future = None
        self._nav2_state = 'down'

    # Exploration goals

    def _request_next_goal(self) -> None:
        req = NextGoal.Request()
        req.last_outcome = self._last_outcome
        self._last_outcome = NextGoal.Request.OUTCOME_NONE
        self._pending_next_goal = True
        self._next_goal_sent_s = self._now()
        future = self._next_goal.call_async(req)
        self._next_goal_future = future
        future.add_done_callback(self._on_next_goal)

    def _check_next_goal_timeout(self, now: float) -> None:
        if not self._pending_next_goal or \
                now - self._next_goal_sent_s <= \
                self._params['next_goal_timeout_s']:
            return
        if self._next_goal_future is not None:
            self._next_goal.remove_pending_request(self._next_goal_future)
        self._next_goal_future = None
        self._pending_next_goal = False
        self.get_logger().warn('next_goal call timed out')
        if self._sm.state == ContractState.EXPLORING and \
                self._goal_purpose is None:
            self._note_wait(now)

    def _note_wait(self, now: float) -> None:
        """Count a period without a goal; too long is a fault."""
        if self._wait_since_s is None:
            self._wait_since_s = now
        elif now - self._wait_since_s > self._params['next_goal_wait_s']:
            self._event(Event.FAULT, 'exploration not ready for '
                        f'{self._params["next_goal_wait_s"]:.0f} s')

    def _on_next_goal(self, future) -> None:
        if future is not self._next_goal_future:
            return                          # timed out and dropped
        self._next_goal_future = None
        self._pending_next_goal = False
        if self._final_face_until is not None and \
                self._goal_purpose is None:
            self._on_final_heading(future.result())
            return
        if self._sm.state != ContractState.EXPLORING or \
                self._goal_purpose is not None or \
                self._gait_change is not None:
            return
        res = future.result()
        if res is None:
            self.get_logger().error('next_goal call failed')
            return
        now = self._now()
        if res.kind == NextGoal.Response.KIND_WAIT:
            self._note_wait(now)
            return
        self._wait_since_s = None
        if res.kind == NextGoal.Response.KIND_NONE:
            left = list(zip(res.unreached_cells[0::2],
                            res.unreached_cells[1::2]))
            p = self._params
            if left and self._auto_retries < p['auto_retry_max']:
                # What the operator did by hand in run10 and run11: go
                # again. The written-off cells get their tries back.
                self._auto_retries += 1
                self._last_outcome = NextGoal.Request.OUTCOME_RETRY
                self._hold_until = self._now() + p['auto_retry_wait_s']
                self.get_logger().warn(
                    f'exploration ended short with {len(left)} cells left '
                    f'{left}: retrying by itself in '
                    f'{p["auto_retry_wait_s"]:.0f} s (try '
                    f'{self._auto_retries} of {p["auto_retry_max"]})')
                return
            self._ended_short = bool(left)
            self._event(
                Event.EXPLORATION_DONE,
                'exploration complete' if not left else
                f'exploration ended short: {len(left)} cells seen but not '
                f'reached {left}')
            return
        if res.kind == NextGoal.Response.KIND_FINAL:
            self._event(Event.FINAL_GOAL,
                        f'heading to the final cell ({res.cell_x}, '
                        f'{res.cell_y})')
            self._send_goal(res.goal, FINAL)
            return
        if res.kind == NextGoal.Response.KIND_STAIRS:
            self._stairs = ((res.cell_x, res.cell_y), res.goal,
                            float(res.heading))
            if self._at(res.goal, self._params['stairs_at_m']):
                # The stairs behaviour turns and steps onto the line-up
                # point itself: no Nav2 goal for the last few decimetres,
                # where Nav2 has no room to turn and its recovery backs the
                # robot up blind (robot runs of 2026-11-25).
                self.get_logger().info(
                    f'at the line-up point for the stairs in cell '
                    f'{self._stairs[0]}: no Nav2 approach')
                self._stairs_step(STAIRS_APPROACH, True, '')
                return
            self.get_logger().info(
                f'lining up for the stairs in cell {self._stairs[0]}')
            self._send_goal(res.goal, STAIRS_APPROACH)
            return
        if res.kind in (NextGoal.Response.KIND_TERRAIN,
                        NextGoal.Response.KIND_CURTAIN):
            terrain = res.kind == NextGoal.Response.KIND_TERRAIN
            self._door = (TERRAIN if terrain else CURTAIN,
                          (res.cell_x, res.cell_y), list(res.route))
            if terrain and self._at(res.goal, self._params['terrain_at_m']):
                # The robot stands near the start of the route (inside the
                # terrain cell after a curtain push, or in the cell before
                # it): no Nav2 approach. The terrain behaviour switches the
                # gait where the robot stands and lines up itself (owner,
                # 2026-11-26: the terrain gait needs no careful line-up, and
                # Nav2's approach and its back-up recovery are what failed).
                self.get_logger().info(
                    f'at the terrain cell {self._door[1]}: no Nav2 approach, '
                    'terrain gait from here')
                self._door_step(TERRAIN_APPROACH, True, '')
                return
            self.get_logger().info(
                f'lining up to cross the terrain cell {self._door[1]}'
                if terrain else
                f'lining up for the curtain from cell {self._door[1]}')
            self._send_goal(res.goal, TERRAIN_APPROACH if terrain
                            else CURTAIN_APPROACH)
            return
        self._send_goal(res.goal, EXPLORE)

    # Nav2

    def _send_goal(self, pose: PoseStamped, purpose: str) -> None:
        self._nav_goal = (pose, purpose)
        self._plan = None
        if self._gait_change is not None:
            # A goal that comes during a gait switch (a detour accepted
            # just then) waits for it and is sent in place of the old one.
            self._gait_change['resume'] = (pose, purpose)
            return
        if self._gait_supervised() and purpose in GAIT_NAV_PURPOSES:
            # The gait for the first stretch is set before the robot moves.
            want = self._gait_wanted(pose)
            if want is not None and \
                    (want[0] == TERRAIN_GAIT) != self._in_terrain_gait:
                self._begin_gait_change(want[0] == TERRAIN_GAIT, want[1],
                                        (pose, purpose))
                return
        goal = NavigateToPose.Goal()
        goal.pose = pose
        self._send_action(self._nav, goal, purpose)

    def _send_action(self, client: ActionClient, goal, purpose: str) -> None:
        self._seq += 1
        seq = self._seq
        self._goal_purpose = purpose
        self._goal_sent_s = self._now()
        # A goal ends any period of waiting for exploration.
        self._wait_since_s = None
        self._goal_handle = None
        future = client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, seq))

    def _on_goal_response(self, future, seq: int) -> None:
        if seq in self._preempted:
            self._preempted.discard(seq)
            return
        if seq != self._seq:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn('Nav2 rejected the goal')
            self._goal_done(self._goal_purpose, succeeded=False)
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self._on_result(f, seq))

    def _on_result(self, future, seq: int) -> None:
        if seq != self._seq or self._goal_purpose is None:
            return
        result = future.result()
        ok = result is not None and \
            result.status == GoalStatus.STATUS_SUCCEEDED
        error = ''
        if self._goal_purpose in BEHAVIOUR_PURPOSES and result is not None:
            ok = ok and result.result.success
            error = result.result.error
            if self._goal_purpose == STAIRS_CROSS:
                self._stairs_engaged = result.result.engaged
            elif self._goal_purpose == TERRAIN_CROSS:
                self._door_engaged = result.result.engaged
        self._goal_done(self._goal_purpose, succeeded=ok, error=error)

    def _cancel_goal(self) -> None:
        """Abandon the current goal without reporting an outcome."""
        self._seq += 1
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._goal_handle = None
        self._goal_purpose = None

    def _drop_goal(self) -> None:
        """Forget the current goal; the next goal sent preempts it in Nav2."""
        if self._goal_handle is None:        # response still to come
            self._preempted.add(self._seq)
        self._seq += 1
        self._goal_handle = None
        self._goal_purpose = None

    def _end_goal(self, purpose: Optional[str]) -> None:
        """
        End the current goal as failed and cancel it in Nav2.

        If ending it starts a queued detour at once, the old goal is left to
        Nav2's preemption instead of being cancelled. A Spin (FACE) is a
        different action that a new navigation goal does not preempt, so it
        is always cancelled.
        """
        handle, seq = self._goal_handle, self._seq
        was_spin = self._goal_purpose in (FACE, FINAL_FACE)
        self._goal_done(purpose, succeeded=False)
        if was_spin:
            if handle is not None:
                handle.cancel_goal_async()
            # else: the late response is cancelled in _on_goal_response
            return
        if self._goal_purpose is not None:   # a queued detour was sent
            if handle is None:
                self._preempted.add(seq)
        elif handle is not None:
            handle.cancel_goal_async()
        # else: the late goal response is cancelled in _on_goal_response

    def _goal_done(self, purpose: Optional[str], succeeded: bool,
                   error: str = '') -> None:
        self._seq += 1
        self._goal_handle = None
        self._goal_purpose = None
        if succeeded and purpose in (EXPLORE, FINAL, STAIRS_CROSS,
                                     TERRAIN_CROSS, CURTAIN_PUSH):
            self._auto_retries = 0          # progress: retries given back
        # The behaviours set gaits themselves: the stairs and a completed
        # terrain crossing end in the ordinary gait, a curtain push in the
        # terrain gait (a wrong guess costs one more request, no more).
        if purpose == STAIRS_CROSS and succeeded:
            self._in_terrain_gait = False
        elif purpose == TERRAIN_CROSS:
            self._in_terrain_gait = self._door_engaged and not succeeded
        elif purpose == CURTAIN_PUSH:
            # Passed or not: the push asked for the terrain gait.
            self._in_terrain_gait = True
        outcome = (NextGoal.Request.OUTCOME_REACHED if succeeded else
                   NextGoal.Request.OUTCOME_FAILED)
        if purpose == EXPLORE:
            self._last_outcome = outcome
        elif purpose == FINAL:
            self._last_outcome = outcome
            if succeeded and self._sm.state == ContractState.FINISHING:
                # In the final cell. This call tells exploration so; its
                # reply says which way the opening is, and the robot turns
                # to face it before the lock is set (owner, 2026-11-25).
                self._final_face_until = \
                    self._now() + self._params['final_face_wait_s']
                self._request_next_goal()
            elif not succeeded:
                self._event(Event.FINAL_FAILED, 'final cell goal failed')
        elif purpose == FINAL_FACE:
            self._finish_in_final('facing the opening' if succeeded
                                  else 'the turn to the opening failed')
        elif purpose in STAIRS_PURPOSES:
            self._stairs_step(purpose, succeeded, error)
        elif purpose in DOOR_PURPOSES:
            self._door_step(purpose, succeeded, error)
        elif purpose == CLEAR_LIDAR:
            if succeeded:
                self.get_logger().info('lidar clear again: carrying on')
            else:
                self._event(Event.FAULT, f'lidar not cleared: {error}')
        elif purpose == DETOUR and succeeded and self._start_face():
            return
        elif purpose in DETOUR_PURPOSES:
            self._face_yaw = None
            req = self._attention.end_active(self._now())
            rid = req.request_id if req else '?'
            result = 'reached' if succeeded else 'not reached'
            self.get_logger().info(
                f'detour {rid} ended ({result}); budget left '
                f'{self._attention.remaining_s():.0f} s')
            self._event(Event.DETOUR_ENDED)
            self._try_queued()

    def _on_final_heading(self, res) -> None:
        """Take exploration's reply in the final cell; turn or finish."""
        if res is None or res.kind == NextGoal.Response.KIND_WAIT:
            return                          # asked again by the loop
        self._final_face_until = None
        if res.kind == NextGoal.Response.KIND_FINAL:
            # The goal reached was short of the middle of the cell (set
            # while the cell was hardly mapped): exploration gives a nearer
            # one. All legs must be inside (owner, 2026-11-25).
            self.get_logger().info('final cell: on to its middle')
            self._send_goal(res.goal, FINAL)
            return
        if res.kind == NextGoal.Response.KIND_NONE and \
                math.isfinite(res.heading):
            self._face_yaw = float(res.heading)
            if self._start_face(FINAL_FACE):
                return
            self._finish_in_final('facing the opening')
            return
        self._finish_in_final('opening not known: not turned')

    def _finish_in_final(self, note: str) -> None:
        """Stop in the final cell, then hand over to launch_seq (SPEC 7.3)."""
        self._final_face_until = None
        if self._sm.mark_finished():
            self._publish_pause()
            self.get_logger().info(f'final cell reached: stopped ({note})')
            if self._params['launch_align_on_arrival']:
                self._event(Event.LAUNCH_ALIGN, 'stopped in the final cell')

    # Stairs: drive to the line-up point (Nav2), then the stairs behaviour.

    def _stairs_step(self, done: str, succeeded: bool, error: str) -> None:
        """Carry on after one step of the stairs sequence ended."""
        failed = NextGoal.Request.OUTCOME_FAILED
        if self._stairs is None:
            return
        cell, lineup, heading = self._stairs
        if done == STAIRS_CROSS:
            self._stairs = None
            if succeeded:
                self._last_outcome = NextGoal.Request.OUTCOME_REACHED
                self._event(Event.STAIRS_DONE, f'stairs in {cell} crossed')
            else:
                # Stop for the operator, whether the crossing aborted on the
                # steps (the robot may be in the AI state) or was refused
                # before the gait switch (a wall, no scan, could not square
                # up): without the ToF the robot is not sent on to another
                # side by itself (owner, 2026-11-25).
                self._last_outcome = failed
                self._stairs_refused = not self._stairs_engaged and \
                    error not in STAIRS_SENSOR_ERRORS
                self._event(Event.FAULT,
                            f'stairs crossing in {cell} failed: {error}')
            return
        if not succeeded and self._at(lineup, self._params['stairs_at_m']):
            # Nav2 gave up within reach of the line-up point: the stairs
            # behaviour does the rest.
            self.get_logger().warn(
                f'stairs {done} failed for cell {cell} within '
                f"{self._params['stairs_at_m']} m of the line-up point: "
                'the crossing lines up by itself')
        elif not succeeded:
            self._stairs = None
            self._last_outcome = failed
            self.get_logger().warn(f'stairs {done} failed for cell {cell}')
            return
        if not self._cross_stairs.server_is_ready():
            self._stairs = None
            self._last_outcome = failed
            self.get_logger().warn('stairs behaviour not available')
            return
        goal = CrossStairs.Goal()
        goal.lineup_pose = lineup
        goal.crossing_heading = heading
        self._event(Event.STAIRS_START, f'crossing the stairs in {cell}')
        self._send_action(self._cross_stairs, goal, STAIRS_CROSS)

    # Terrain cells and curtains: line up (Nav2), then their behaviour.

    def _at(self, pose: PoseStamped, within_m: Optional[float] = None) -> bool:
        """Return whether the robot stands near a map pose (door_at_m)."""
        p = self._params
        if within_m is None:
            within_m = p['door_at_m']
        robot = lookup_2d(self._tf_buffer, p['map_frame'],
                          p['footprint_frame'])
        return robot is not None and math.hypot(
            pose.pose.position.x - robot.x,
            pose.pose.position.y - robot.y) <= within_m

    def _door_failed(self, why: str) -> None:
        self._door = None
        self._curtain_wait_until = None
        self._last_outcome = NextGoal.Request.OUTCOME_FAILED
        self.get_logger().warn(why)

    def _door_step(self, done: str, succeeded: bool, error: str) -> None:
        """Carry on after one step of a terrain or curtain crossing ended."""
        if self._door is None:
            return
        kind, cell, route = self._door
        if done == TERRAIN_CROSS:
            self._door = None
            if succeeded:
                self._last_outcome = NextGoal.Request.OUTCOME_REACHED
                self._event(Event.TERRAIN_DONE,
                            f'terrain cell {cell} crossed')
            elif self._door_engaged and self._params['terrain_fail_pauses']:
                # Stop for the operator: the robot may stand inside the
                # terrain cell in the terrain gait.
                self._last_outcome = NextGoal.Request.OUTCOME_FAILED
                self._event(Event.FAULT,
                            f'terrain crossing in {cell} failed: {error}')
            elif self._door_engaged:
                # Carry on (owner, 2026-11-26): the robot stays in the
                # terrain gait, which is safe on flat floor too, and
                # exploration chooses again from where it stands.
                self._last_outcome = NextGoal.Request.OUTCOME_FAILED
                self._event(Event.TERRAIN_DONE,
                            f'terrain crossing in {cell} failed: {error}; '
                            'exploring on in the terrain gait')
            else:
                self._last_outcome = NextGoal.Request.OUTCOME_FAILED
                self._event(Event.TERRAIN_DONE,
                            f'terrain cell {cell} not crossed from here: '
                            f'{error}')
            return
        if done == CURTAIN_PUSH:
            self._door = None
            self._last_outcome = NextGoal.Request.OUTCOME_REACHED \
                if succeeded else NextGoal.Request.OUTCOME_FAILED
            self._event(Event.CURTAIN_DONE,
                        f'curtain from cell {cell} passed' if succeeded else
                        f'curtain from cell {cell} not passed: {error}')
            return
        if not succeeded and done == TERRAIN_APPROACH and \
                self._at(route[0], self._params['terrain_at_m']):
            # Nav2 gave up within reach of the route's start: near enough
            # for the terrain behaviour, which lines up itself.
            self.get_logger().info(
                f'terrain approach for cell {cell} failed near the route: '
                'terrain gait from here')
            succeeded = True
        if not succeeded:
            self._door_failed(f'{done} failed for cell {cell}')
        elif done == TERRAIN_APPROACH:
            if not self._cross_terrain.server_is_ready():
                self._door_failed('terrain behaviour not available')
                return
            self._door_engaged = False
            self._event(Event.TERRAIN_START,
                        f'crossing the terrain cell {cell}')
            self._send_action(self._cross_terrain,
                              CrossTerrain.Goal(route=route), TERRAIN_CROSS)
        else:
            # Lined up at the curtain: push only on a fresh hint (SPEC 7.3).
            self._curtain_wait_until = \
                self._now() + self._params['curtain_wait_s']
            self._curtain_wait(self._now())

    def _curtain_side_fresh(self, now: float) -> bool:
        """Return whether a fresh hint names the curtain being approached."""
        route = self._door[2]
        map_from_arena = lookup_2d(self._tf_buffer, self._params['map_frame'],
                                   self._params['arena_frame'])
        if map_from_arena is None:
            return False
        inv = map_from_arena.inverse()
        cells = set()
        for ps in (route[0], route[-1]):
            ax, ay = inv.apply(ps.pose.position.x, ps.pose.position.y)
            cells.add((int(math.floor(ax / self._pitch + 0.5)),
                       int(math.floor(ay / self._pitch + 0.5))))
        return any({h.near, h.far} == cells
                   for h in self._hints.fresh_curtains(now))

    def _curtain_wait(self, now: float) -> None:
        """Start the push once a fresh hint is there; give up after a while."""
        if self._door is None:
            self._curtain_wait_until = None
            return
        kind, cell, route = self._door
        # Owner, 2026-11-27: a curtain hint stays good for the run; the push
        # no longer waits for one under curtain_hint_max_age_s old
        # (curtain_fresh_hint_required true: as docs/SPEC.md 7.3 has it).
        if not self._params['curtain_fresh_hint_required'] or \
                self._curtain_side_fresh(now):
            self._curtain_wait_until = None
            if not self._push_curtain.server_is_ready():
                self._door_failed('curtain behaviour not available')
                return
            goal = PushCurtain.Goal()
            goal.start_pose = route[0]
            a, b = route[0].pose.position, route[-1].pose.position
            goal.push_distance_m = float(math.hypot(b.x - a.x, b.y - a.y))
            self._event(Event.CURTAIN_START,
                        f'pushing through the curtain from cell {cell}')
            self._send_action(self._push_curtain, goal, CURTAIN_PUSH)
        elif now > self._curtain_wait_until:
            self._door_failed(
                f'no fresh curtain hint at cell {cell}: not pushing')

    # Gait with terrain cells driven through (core/terrain_gait.py)

    def _on_terrain_cells(self, msg: Int32MultiArray) -> None:
        d = list(msg.data)
        cells = frozenset(zip(d[0::2], d[1::2]))
        if cells and self._imu_sub is None:
            self._imu_sub = self.create_subscription(
                Imu, self._params['imu_topic'], self._on_imu,
                qos_profile_sensor_data)
        if cells != self._terrain_cells:
            self._terrain_cells = cells
            self.get_logger().info(
                f'terrain cells {sorted(cells)}: terrain gait in and '
                'before them')

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        if not self._imu_guard.accept(imu_stamp_s(msg),
                                      (q.x, q.y, q.z, q.w)):
            return                      # a nonsense sample
        roll, pitch, _ = rpy_from_quat((q.x, q.y, q.z, q.w))
        self._tilt = max(self._tilt, abs(pitch), abs(roll))

    def _on_plan(self, msg: Path) -> None:
        if self._goal_purpose not in GAIT_NAV_PURPOSES or not msg.poses:
            return
        step = max(1, len(msg.poses) // PLAN_MAX_POINTS)
        self._plan = [(ps.pose.position.x, ps.pose.position.y)
                      for ps in msg.poses[::step]]

    def _gait_supervised(self) -> bool:
        """Return whether this node switches the gait while Nav2 drives."""
        return self._params['terrain_drive_through'] or \
            self._whole_run

    def _note_explored(self) -> None:
        """Record the cell whose middle the robot stands in."""
        robot = self._robot_in_arena()
        if robot is None:
            return
        cell = (int(math.floor(robot[0] / self._pitch + 0.5)),
                int(math.floor(robot[1] / self._pitch + 0.5)))
        if math.hypot(robot[0] - cell[0] * self._pitch,
                      robot[1] - cell[1] * self._pitch) <= \
                self._params['detour_explored_radius_m']:
            self._explored.add(cell)

    def _detour_block(self, req: Request, robot) -> str:
        """
        Return why a detour is not taken now, or ''.

        Owner, 2026-11-27 (run69: a detour back to the explored cell (2, 0)
        was accepted with the robot on a tile, and turned it round there):
        no detour to a cell already explored, and none while the robot is
        on or beside terrain or a gait switch is under way (docs/SPEC.md
        7.3: no detours on terrain; the state stays EXPLORING there since
        terrain cells are driven through).
        """
        p = self._params
        if not p['detour_explored_cells'] and \
                tuple(req.cell) in self._explored:
            return f'cell {tuple(req.cell)} already explored'
        if self._gait_supervised() and (
                self._gait_change is not None or self._tilt_track.up or (
                    robot is not None and not clear_of(
                        robot[0], robot[1], self._terrain_cells,
                        self._pitch, p['terrain_clear_m']))):
            return 'on or beside terrain'
        return ''

    def _note_tilt(self) -> None:
        """Follow the tilt and the level travel, whatever the state."""
        if self._imu_sub is None:
            return
        robot = self._robot_in_arena()
        if robot is not None:
            tilt, self._tilt = self._tilt, 0.0
            self._tilt_track.note(robot[0], robot[1], tilt)

    def _gait_wanted(self, pose: Optional[PoseStamped] = None):
        """
        Return (gait, why) for where the robot stands and is heading, or None.

        pose: a goal about to be sent (the straight line to it is checked);
        without it, the goal now driven, by Nav2's plan once it has come.
        """
        p = self._params
        if self._whole_run:
            return TERRAIN_GAIT, 'the whole run is walked in it'
        robot = self._robot_in_arena()
        map_from_arena = lookup_2d(self._tf_buffer, p['map_frame'],
                                   p['arena_frame'])
        if robot is None or map_from_arena is None:
            return None
        inv = map_from_arena.inverse()
        path = None
        if pose is not None:
            path = [(pose.pose.position.x, pose.pose.position.y)]
        elif self._goal_purpose in GAIT_NAV_PURPOSES and \
                self._nav_goal is not None:
            g = self._nav_goal[0].pose.position
            path = self._plan or [(g.x, g.y)]
        ahead = None
        if path:
            pts = [tuple(float(v) for v in inv.apply(x, y)) for x, y in path]
            ahead = terrain_ahead(pts, robot, self._terrain_cells,
                                  self._pitch, p['terrain_ahead_m'])
        tt = self._tilt_track

        def view(props: float) -> GaitView:
            return GaitView(self._in_terrain_gait, robot,
                            self._terrain_cells, ahead, tt.up,
                            tt.episodes > 0, tt.level_m, props)

        want = choose_gait(self._gait_params, view(0.0))
        if want[0] != TERRAIN_GAIT and self._in_terrain_gait and \
                self._map_msg is not None:
            # About to go back to the ordinary gait: only in a cell
            # without props (owner, 2026-11-26).
            m = self._map_msg
            grid = Grid.from_flat(
                m.info.width, m.info.height, m.info.resolution,
                m.info.origin.position.x, m.info.origin.position.y, m.data)
            cell = (int(math.floor(robot[0] / self._pitch + 0.5)),
                    int(math.floor(robot[1] / self._pitch + 0.5)))
            want = choose_gait(self._gait_params, view(props_area_m2(
                grid, GridThresholds(p['free_max'], p['occupied_min']),
                map_from_arena, cell, self._pitch,
                p['terrain_props_inset_m'])))
        return want

    def _gait_step(self, now: float) -> bool:
        """Carry on or begin a gait change; True while one is under way."""
        if not self._gait_supervised():
            return False
        if self._gait_change is not None:
            self._gait_change_step(now)
            return True
        if self._sm.state not in (ContractState.EXPLORING,
                                  ContractState.APPROACHING,
                                  ContractState.FINISHING) or \
                self._goal_purpose not in (None,) + GAIT_NAV_PURPOSES or \
                self._curtain_wait_until is not None or \
                self._final_face_until is not None or \
                now < self._hold_until or self._lidar_covered or \
                not (self._terrain_cells or self._in_terrain_gait or
                     self._whole_run):
            return False
        want = self._gait_wanted()
        if want is None:
            return False
        terrain = want[0] == TERRAIN_GAIT
        if terrain == self._in_terrain_gait:
            if terrain and want[1] != self._gait_note:
                self._gait_note = want[1]
                self.get_logger().info(f'terrain gait kept: {want[1]}')
            return False
        if not terrain and self._goal_purpose is None:
            # Standing between goals: the next goal may lead straight back
            # onto the terrain. Decided when it is sent (_send_goal).
            return False
        resume = self._nav_goal if self._goal_purpose is not None else None
        self._begin_gait_change(terrain, want[1], resume)
        return True

    def _begin_gait_change(self, terrain: bool, why: str, resume) -> None:
        """Stop, request the gait, then send the goal again (resume)."""
        if self._goal_purpose is not None:
            self._cancel_goal()
        self._gait_note = ''
        self._gait_change = {
            'terrain': terrain, 'resume': resume, 'tries': 0,
            'future': None, 'sent_s': 0.0, 'settling': False,
            'at': self._now() + self._params['gait_stop_hold_s']}
        self.get_logger().info(
            f'{"terrain" if terrain else "ordinary"} gait: {why}; '
            'standing for the switch')

    def _gait_change_step(self, now: float) -> None:
        p = self._params
        ch = self._gait_change
        if ch['future'] is not None:
            if now - ch['sent_s'] > p['gait_request_timeout_s']:
                self._set_gait.remove_pending_request(ch['future'])
                ch['future'] = None
                self._gait_changed(ch, False, 'no reply')
            return
        if now < ch['at']:
            return
        if ch['settling']:
            self._gait_change = None
            if ch['resume'] is not None:
                self._send_goal(*ch['resume'])
            return
        if not self._set_gait.service_is_ready():
            self._gait_changed(ch, False, 'gait service not available')
            return
        ch['sent_s'] = now
        ch['future'] = self._set_gait.call_async(SetGait.Request(
            gait=SetGait.Request.GAIT_TERRAIN if ch['terrain']
            else SetGait.Request.GAIT_NORMAL))
        ch['future'].add_done_callback(self._on_gait_reply)

    def _on_gait_reply(self, future) -> None:
        ch = self._gait_change
        if ch is None or future is not ch['future']:
            return                      # stopped, or timed out and dropped
        ch['future'] = None
        res = future.result()
        if res is not None and res.success:
            self._gait_changed(ch, True, '')
        elif res is not None and res.error == ERR_NOT_STOPPED and \
                ch['tries'] < self._params['gait_retries']:
            ch['tries'] += 1
            ch['at'] = self._now() + self._params['gait_retry_s']
        else:
            self._gait_changed(ch, False,
                               'no response' if res is None else res.error)

    def _gait_changed(self, ch: dict, ok: bool, error: str) -> None:
        """
        Take the gait as changed and let it settle before the goal.

        A request that failed is not repeated (without robot output there
        is no gait to set; a robot that will not take the gait is not
        stopped again and again): the run carries on.
        """
        name = 'terrain' if ch['terrain'] else 'ordinary'
        self._in_terrain_gait = ch['terrain']
        ch['settling'] = True
        if ok:
            ch['at'] = self._now() + self._params['gait_settle_s']
            self.get_logger().info(f'{name} gait requested')
        else:
            ch['at'] = self._now()
            self.get_logger().warn(
                f'{name} gait not set ({error}): carrying on without it')

    # Covered lidar (P5-D9, P5-D10)

    def _on_lidar_covered(self, msg: Bool) -> None:
        if msg.data != self._lidar_covered:
            self.get_logger().warn('lidar reported covered' if msg.data
                                   else 'lidar reported clear')
        self._lidar_covered = msg.data

    def _start_clear_lidar(self) -> None:
        """Drop the Nav2 goal and turn until the lidar sees again."""
        if not self._clear_lidar.server_is_ready():
            self._event(Event.FAULT, 'lidar covered and the behaviour that '
                        'clears it is not available')
            return
        if self._goal_purpose is not None:
            # The dropped goal is neither reached nor failed. With no goal
            # running, the outcome of the last one (a curtain just passed)
            # is still to be reported and is kept.
            self._cancel_goal()
            self._last_outcome = NextGoal.Request.OUTCOME_NONE
        self._stairs = None
        self._door = None
        self._gait_change = None
        if self._sm.state == ContractState.FINISHING:
            self._event(Event.FINAL_FAILED, 'lidar covered on the way to '
                        'the final cell')
        self.get_logger().warn('lidar covered: turning until it is clear')
        self._send_action(self._clear_lidar, ClearLidar.Goal(), CLEAR_LIDAR)

    def _start_face(self, purpose: str = FACE) -> bool:
        """Turn on the spot to the yaw to face; False if not needed."""
        p = self._params
        if self._face_yaw is None:
            return False
        robot = lookup_2d(self._tf_buffer, p['map_frame'],
                          p['footprint_frame'])
        turn = None if robot is None else math.atan2(
            math.sin(self._face_yaw - robot.yaw),
            math.cos(self._face_yaw - robot.yaw))
        self._face_yaw = None
        if turn is None or abs(turn) <= p['face_tolerance_rad']:
            return False
        if not self._spin.server_is_ready():
            self.get_logger().warn('spin server not ready: not turned to '
                                   'face the target')
            return False
        goal = Spin.Goal()
        goal.target_yaw = float(turn)
        goal.time_allowance.sec = int(p['face_time_allowance_s'])
        self.get_logger().info(
            f'turning {math.degrees(turn):.0f} deg to face the '
            f'{"opening of the final cell" if purpose == FINAL_FACE else "target"}')
        self._send_action(self._spin, goal, purpose)
        return True

    # Attention requests

    def _robot_in_arena(self):
        p = self._params
        t = lookup_2d(self._tf_buffer, p['arena_frame'], p['footprint_frame'])
        return None if t is None else (t.x, t.y)

    def _on_attention(self, msg: AttentionRequest) -> None:
        req = Request(msg.request_id, msg.type, msg.cancel, msg.has_target,
                      (msg.cell_x, msg.cell_y), msg.has_point,
                      (msg.point.x, msg.point.y), msg.priority,
                      _seconds(msg.expires), msg.reason)
        robot = self._robot_in_arena()
        if robot is None and not req.cancel:
            self.get_logger().info(
                f'attention {req.request_id} declined: no arena pose')
            return
        # No detour while lining up for the stairs, terrain or a curtain,
        # nor while the lidar is being cleared.
        state = ContractState.ON_STAIRS if self._goal_purpose in \
            STAIRS_PURPOSES + DOOR_PURPOSES + (CLEAR_LIDAR,) \
            or self._curtain_wait_until is not None else self._sm.state
        block = '' if req.cancel else self._detour_block(req, robot)
        if block:
            self.get_logger().info(
                f'attention {req.request_id} ({req.reason or "no reason"}): '
                f'decline, {block}')
            return
        decision = self._attention.offer(req, self._now(), robot or (0, 0),
                                         state)
        self.get_logger().info(
            f'attention {req.request_id} ({req.reason or "no reason"}): '
            f'{decision.action}, {decision.reason}')
        if decision.action == ACCEPT:
            self._start_detour(decision.request, robot)
        elif decision.action == CANCEL_ACTIVE:
            self._end_goal(DETOUR)

    def _start_detour(self, req: Request, robot) -> None:
        p = self._params
        map_from_arena = lookup_2d(self._tf_buffer, p['map_frame'],
                                   p['arena_frame'])
        if map_from_arena is None:
            self._attention.end_active(self._now())
            return
        if self._goal_purpose == EXPLORE:
            self._drop_goal()            # abandoned, not failed; preempted
        x, y, yaw = self._attention.approach_pose(req, robot)
        mx, my = map_from_arena.apply(x, y)
        self._face_yaw = yaw + map_from_arena.yaw if req.has_point else None
        pose = PoseStamped()
        pose.header.frame_id = p['map_frame']
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(mx), float(my)
        qx, qy, qz, qw = quat_from_rpy(0.0, 0.0, yaw + map_from_arena.yaw)
        pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        self._event(Event.DETOUR_ACCEPTED,
                    f'detour {req.request_id} to cell {req.cell}')
        self._send_goal(pose, DETOUR)

    def _try_queued(self) -> None:
        robot = self._robot_in_arena()
        if robot is None:
            return
        d = self._attention.next_queued(self._now(), robot, self._sm.state)
        if d is not None and d.action == ACCEPT:
            block = self._detour_block(d.request, robot)
            if block:
                self._attention.end_active(self._now())
                self.get_logger().info(
                    f'attention {d.request.request_id}: dropped from the '
                    f'queue, {block}')
                return
            self.get_logger().info(
                f'attention {d.request.request_id}: accepted from queue')
            self._start_detour(d.request, robot)

    # Other inputs

    def _on_hint(self, msg: Hint) -> None:
        h = PlainHint(msg.hint_id, msg.kind,
                      (msg.near_cell_x, msg.near_cell_y),
                      (msg.far_cell_x, msg.far_cell_y),
                      (msg.position.x, msg.position.y), msg.confidence,
                      _seconds(msg.header.stamp))
        result = self._hints.add(h)
        if result == 'new':
            self.get_logger().info(
                f'hint {h.hint_id} kind {h.kind} at cell {h.near}'
                f'{"" if h.near == h.far else f" -> {h.far}"}')
        elif result not in ('updated', 'stale'):
            self.get_logger().warn(f'hint {h.hint_id} ignored: {result}')

    def _on_report(self, msg: Report) -> None:
        self.get_logger().debug(
            f'report task={msg.task_id} status={msg.status}')

    def _on_map(self, msg: OccupancyGrid) -> None:
        if self._params['terrain_drive_through']:
            self._map_msg = msg         # read for props in the robot's cell
        self.get_logger().debug(
            f'map {msg.info.width}x{msg.info.height}')

    def destroy_node(self) -> None:
        """Destroy the action clients, then the node."""
        self._cross_stairs.destroy()
        self._push_curtain.destroy()
        self._nav.destroy()
        self._spin.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the mission control node."""
    run(MissionControlNode, args)


if __name__ == '__main__':
    main()
