"""
Exploration node (SPEC_MISSION_NAV.md 5.2; PLAN_P3_MISSION_NAV.md task 6).

Keeps the explorer (core/explore.py) up to date from /map, the arena frame
and the robot pose, and answers /mission_nav/next_goal for mission control.
It never sends goals to Nav2 itself (P3-D2).

A failed goal is classified (core/goal_failures.py; overnight plan D2) from
the Nav2 warnings on /rosout while it ran, the age of the robot pose
transform and the age of the map; failures that do not count against the
cell are retried later, after the costmaps are cleared.
"""

from collections import deque
import time
from typing import Optional, Tuple

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, INTEGER_ARRAY, STRING, STRING_ARRAY,
    declare_typed)
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_interfaces.srv import NextGoal
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, Float64MultiArray, Int32MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from lite3_mission.core.cells import (
    CellParams, cell_centre, load_cell_pitch, side_segment)
from lite3_mission.core.explore import (
    CELL, CURTAIN, ExploreParams, Explorer, FAILED, FINAL, FRONTIER, Goal,
    REACHED, STAIRS, TERRAIN, WAIT)
from lite3_mission.core.frames import quat_from_rpy
from lite3_mission.core.goal_failures import (
    classify, FailureEvidence)
from lite3_mission.core.grid import Grid, GridThresholds, Transform2D
from lite3_mission.core.keepout import cell_pairs
from lite3_mission.core.walls import WallParams
from lite3_mission.nodes.tf_util import lookup_2d

MARKER_QUEUE_DEPTH = 1
LOG_QUEUE_DEPTH = 200
NAV2_LINES_KEPT = 400               # recent Nav2 warnings kept for a goal
LOG_WARN = 30                       # rcl_interfaces/Log WARN (a bytes constant in rclpy)
# Start cell sides as arena directions from the start (+X ahead, +Y left).
PRIOR_SIDE_DIRECTIONS = {'back': (-1, 0), 'left': (0, 1), 'right': (0, -1)}
GREEN = ColorRGBA(r=0.1, g=0.8, b=0.1, a=0.5)
YELLOW = ColorRGBA(r=0.9, g=0.8, b=0.1, a=0.5)
RED = ColorRGBA(r=0.9, g=0.1, b=0.1, a=0.5)
BLUE = ColorRGBA(r=0.1, g=0.3, b=0.9, a=0.9)
KINDS = {CELL: NextGoal.Response.KIND_CELL,
         FRONTIER: NextGoal.Response.KIND_FRONTIER,
         FINAL: NextGoal.Response.KIND_FINAL,
         STAIRS: NextGoal.Response.KIND_STAIRS,
         TERRAIN: NextGoal.Response.KIND_TERRAIN,
         CURTAIN: NextGoal.Response.KIND_CURTAIN}


def prior_sides(on: bool, names) -> Tuple[Tuple[int, int], ...]:
    """Return the start cell's prior wall directions from the parameters."""
    if not on:
        return ()
    unknown = [n for n in names if n not in PRIOR_SIDE_DIRECTIONS]
    if unknown or not names:
        raise ValueError(
            f'start_cell_prior_sides: {list(names)}; use back, left, right '
            '(the side ahead is always open)')
    return tuple(PRIOR_SIDE_DIRECTIONS[n] for n in dict.fromkeys(names))


class ExplorationNode(Node):
    """Chooses the next exploration goal on request."""

    def __init__(self) -> None:
        super().__init__('exploration')
        p = self._params = declare_typed(self, {
            'map_topic': STRING,
            'next_goal_service': STRING,
            'markers_topic': STRING,
            'map_frame': STRING,
            'footprint_frame': STRING,
            'arena_frame': STRING,
            'arena_yaml_path': STRING,
            'pose_rate_hz': DOUBLE,
            'map_update_period_s': DOUBLE,
            'free_max': INTEGER,
            'occupied_min': INTEGER,
            'cell_turn_rad': DOUBLE,
            'cell_reach_m': DOUBLE,
            'cell_inner_margin_m': DOUBLE,
            'cell_min_free_frac': DOUBLE,
            'max_goal_attempts': INTEGER,
            'robot_clearance_m': DOUBLE,
            'side_band_m': DOUBLE,
            'side_end_margin_m': DOUBLE,
            'wall_min_frac': DOUBLE,
            'open_min_frac': DOUBLE,
            'arena_window_cells': INTEGER,
            'opening_clear_depth_cells': INTEGER,
            'max_arena_cells': INTEGER,
            'stairs_cells_topic': STRING,
            'stairs_lineup_distance_m': DOUBLE,
            'stairs_lineup_search_m': DOUBLE,
            'stairs_side_band_m': DOUBLE,
            'stairs_walled_sides': BOOL,
            'stairs_refused_within_m': DOUBLE,
            'stairs_retry_from_cell': BOOL,
            'stairs_retry_min_m': DOUBLE,
            'final_centre_tol_m': DOUBLE,
            'terrain_cells_topic': STRING,
            'curtain_sides_topic': STRING,
            'final_boundary_topic': STRING,
            'terrain_turn_penalty_m': DOUBLE,
            'dead_end_setback_m': DOUBLE,
            'retry_backoff_s': DOUBLE,
            'retry_backoff_max_s': DOUBLE,
            'retry_max': INTEGER,
            'retry_collision': BOOL,
            'tf_stale_s': DOUBLE,
            'map_fresh_s': DOUBLE,
            'nav2_log_topic': STRING,
            'clear_costmap_services': STRING_ARRAY,
            'retry_written_off_service': STRING,
            'wait_recheck_s': DOUBLE,
            'start_cell_prior_walls': BOOL,
            'start_cell_prior_sides': STRING_ARRAY,
            'final_boundary_stop_m': DOUBLE,
            'arena_block_short_cells': INTEGER,
            'arena_block_long_cells': INTEGER,
            'arena_block_max_unknown_sides': INTEGER,
            'min_frontier_size_m': DOUBLE,
            'frontier_search_m': DOUBLE,
            'frontier_penalty_m': DOUBLE,
            'frontier_max_attempts': INTEGER,
            'frontier_memory_m': DOUBLE,
            'robot_search_m': DOUBLE,
            'virtual_wall_half_m': DOUBLE,
            'final_cell_set': BOOL,
            'final_cell': INTEGER_ARRAY,
            'allowed_cells_set': BOOL,
            'allowed_cells': INTEGER_ARRAY,
        })
        if not p['arena_yaml_path']:
            raise ValueError('arena_yaml_path is empty (set by the launch)')
        if p['pose_rate_hz'] <= 0.0 or p['map_update_period_s'] <= 0.0:
            raise ValueError('pose_rate_hz and map_update_period_s > 0')
        if p['cell_turn_rad'] != 0.0:
            self.get_logger().warn('cell_turn_rad is not implemented (P3)')
        pitch = load_cell_pitch(p['arena_yaml_path'])
        override = None
        if p['final_cell_set'] or p['allowed_cells_set']:
            self.get_logger().warn(
                'final_cell or allowed_cells set by hand: lab only; entering '
                'arena-specific information is not allowed in competition '
                'runs (booklet v6.3, H and K.2)')
        if p['final_cell_set']:
            if len(p['final_cell']) != 2:
                raise ValueError('final_cell must be [i, j]')
            override = (int(p['final_cell'][0]), int(p['final_cell'][1]))
        allowed = frozenset(cell_pairs(p['allowed_cells'])) \
            if p['allowed_cells_set'] else None
        if allowed is not None and override is not None \
                and override not in allowed:
            raise ValueError('final_cell is not in allowed_cells')
        self._explorer = Explorer(
            ExploreParams(
                cells=CellParams(pitch, p['cell_inner_margin_m'],
                                 p['cell_min_free_frac'], p['cell_reach_m'],
                                 p['max_goal_attempts']),
                walls=WallParams(pitch, p['side_band_m'],
                                 p['side_end_margin_m'], p['wall_min_frac'],
                                 p['open_min_frac'], p['arena_window_cells'],
                                 p['opening_clear_depth_cells'],
                                 p['max_arena_cells'],
                                 p['arena_block_short_cells'],
                                 p['arena_block_long_cells'],
                                 p['arena_block_max_unknown_sides']),
                thresholds=GridThresholds(p['free_max'], p['occupied_min']),
                clearance_m=p['robot_clearance_m'],
                min_frontier_size_m=p['min_frontier_size_m'],
                frontier_search_m=p['frontier_search_m'],
                frontier_penalty_m=p['frontier_penalty_m'],
                frontier_max_attempts=p['frontier_max_attempts'],
                frontier_memory_m=p['frontier_memory_m'],
                robot_search_m=p['robot_search_m'],
                virtual_wall_half_m=p['virtual_wall_half_m'],
                lineup_distance_m=p['stairs_lineup_distance_m'],
                lineup_search_m=p['stairs_lineup_search_m'],
                stairs_side_band_m=p['stairs_side_band_m'],
                stairs_walled_sides=p['stairs_walled_sides'],
                stairs_refused_within_m=p['stairs_refused_within_m'],
                stairs_retry_from_cell=p['stairs_retry_from_cell'],
                stairs_retry_min_m=p['stairs_retry_min_m'],
                final_centre_tol_m=p['final_centre_tol_m'],
                turn_penalty_m=p['terrain_turn_penalty_m'],
                dead_end_setback_m=p['dead_end_setback_m'],
                final_boundary_stop_m=p['final_boundary_stop_m'],
                retry_backoff_s=p['retry_backoff_s'],
                retry_backoff_max_s=p['retry_backoff_max_s'],
                retry_max=p['retry_max'],
                retry_collision=p['retry_collision'],
                start_prior_sides=prior_sides(
                    p['start_cell_prior_walls'],
                    p['start_cell_prior_sides'])),
            final_cell_override=override,
            allowed_cells=allowed)
        self._pitch = pitch
        self._map: Optional[OccupancyGrid] = None
        self._map_dirty = False
        self._map_ready = False
        self._last_goal: Optional[Goal] = None
        # Exploration is complete only on a map received after the last goal
        # ended, so the view from the last goal (e.g. out of the opening) is in.
        self._map_received_s = -1e9
        self._map_used_s = -1e9
        self._goal_ended_s = -1e9
        self._last_door = None
        self._last_opening = None
        self._last_priors = None
        self._last_rechecked = frozenset()
        # Failure evidence for the goal out now (overnight plan D2).
        self._goal_served_s = 0.0
        self._max_tf_age_s = 0.0
        self._tf_ok_s: Optional[float] = None
        self._nav2_lines = deque(maxlen=NAV2_LINES_KEPT)    # (time, text)
        self._waiting_logged = False
        self._stale_logged = False
        self._wait_until = -1e9
        self._log_sub = self.create_subscription(
            Log, p['nav2_log_topic'], self._on_log, LOG_QUEUE_DEPTH)
        self._retry_srv = self.create_service(
            Trigger, p['retry_written_off_service'], self._on_retry_written_off)
        self._clear_clients = [
            self.create_client(ClearEntireCostmap, name)
            for name in p['clear_costmap_services']]

        self._stairs_sub = self.create_subscription(
            Int32MultiArray, p['stairs_cells_topic'], self._on_stairs,
            contract_qos.LATCHED)
        self._terrain_sub = self.create_subscription(
            Int32MultiArray, p['terrain_cells_topic'], self._on_terrain,
            contract_qos.LATCHED)
        self._final_sub = self.create_subscription(
            Float64MultiArray, p['final_boundary_topic'],
            self._on_final_boundary, contract_qos.LATCHED)
        self._curtain_sub = self.create_subscription(
            Int32MultiArray, p['curtain_sides_topic'], self._on_curtains,
            contract_qos.LATCHED)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._map_sub = self.create_subscription(
            OccupancyGrid, p['map_topic'], self._on_map,
            contract_qos.LATCHED)
        self._markers = self.create_publisher(
            MarkerArray, p['markers_topic'], MARKER_QUEUE_DEPTH)
        self._srv = self.create_service(
            NextGoal, p['next_goal_service'], self._on_next_goal)
        self._pose_timer = self.create_timer(
            1.0 / p['pose_rate_hz'], self._on_pose_timer)
        self._map_timer = self.create_timer(
            p['map_update_period_s'], self._update_map)
        self.get_logger().info(
            f'exploration started (cell pitch {pitch} m'
            + (f', allowed cells {sorted(allowed)})' if allowed else ')'))

    # Inputs

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg
        self._map_dirty = True
        self._map_received_s = self._now()

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup(self, parent: str, child: str) -> Optional[Transform2D]:
        return lookup_2d(self._tf_buffer, parent, child)

    def _pose(self) -> Optional[Tuple[float, float]]:
        p = self._params
        t = self._lookup(p['map_frame'], p['footprint_frame'])
        return None if t is None else (t.x, t.y)

    def _update_map(self) -> None:
        if not self._map_dirty or self._map is None:
            return
        p = self._params
        arena = self._lookup(p['map_frame'], p['arena_frame'])
        if arena is None:
            return
        m = self._map
        grid = Grid.from_flat(m.info.width, m.info.height,
                              m.info.resolution, m.info.origin.position.x,
                              m.info.origin.position.y, m.data)
        t0 = time.monotonic()
        self._map_used_s = self._map_received_s
        self._explorer.update_map(grid, arena)
        self._map_dirty = False
        self._map_ready = True
        self.get_logger().debug(
            f'map update {grid.shape} in {time.monotonic() - t0:.2f} s')
        model = self._explorer.model
        priors = self._explorer.prior_walls
        if priors != self._last_priors:
            if self._last_priors is None:
                self.get_logger().info(
                    f'start cell prior walls in force: {sorted(priors)}')
            else:
                self.get_logger().info(
                    f'start cell prior wall {sorted(self._last_priors - priors)}'
                    f' dropped: the map shows it open; left {sorted(priors)}')
            self._last_priors = priors
        if model.door != self._last_door:
            self._last_door = model.door
            if model.door is not None:
                self.get_logger().info(
                    f'arena block found by shape; doorway {model.door}; '
                    f'final cell {model.final_cell}')
        if model.opening != self._last_opening:
            self._last_opening = model.opening
            if model.opening is not None:
                self.get_logger().info(
                    f'outer opening found at {model.opening}; final cell '
                    f'{model.final_cell}; arena {len(model.arena)} cells')
                configured = self._explorer.final_cell_override
                if configured is not None and configured != model.final_cell:
                    self.get_logger().warn(
                        f'detected final cell {model.final_cell} differs from '
                        f'configured {configured}; using the configured one')
        self._publish_markers()

    def _on_stairs(self, msg: Int32MultiArray) -> None:
        cells = frozenset(cell_pairs(list(msg.data)))
        if cells != self._explorer.stairs_cells:
            self._explorer.stairs_cells = cells
            self._map_dirty = True
            self.get_logger().info(
                f'stairs cells {sorted(cells)}: closed to goals and paths')

    def _on_terrain(self, msg: Int32MultiArray) -> None:
        cells = frozenset(cell_pairs(list(msg.data)))
        if cells != self._explorer.terrain_cells:
            self._explorer.terrain_cells = cells
            self._map_dirty = True
            self.get_logger().info(
                f'terrain cells {sorted(cells)}: closed to goals and paths, '
                'crossed by the terrain behaviour')

    def _on_final_boundary(self, msg: Float64MultiArray) -> None:
        d = list(msg.data)
        if len(d) != 6:
            return
        tape = ((int(d[0]), int(d[1])), (int(d[2]), int(d[3])),
                (float(d[4]), float(d[5])))
        if tape != self._explorer.final_boundary:
            new_side = self._explorer.final_boundary is None or \
                self._explorer.final_boundary[:2] != tape[:2]
            self._explorer.final_boundary = tape
            self._map_dirty = True
            if new_side:
                self.get_logger().info(
                    f'final cell {tape[0]} from the tape across its opening '
                    f'towards {tape[1]}')

    def _on_curtains(self, msg: Int32MultiArray) -> None:
        flat = list(msg.data)
        if len(flat) % 4:
            return
        sides = frozenset(
            tuple(sorted([(flat[k], flat[k + 1]),
                          (flat[k + 2], flat[k + 3])]))
            for k in range(0, len(flat), 4))
        if sides != self._explorer.curtain_sides:
            self._explorer.curtain_sides = sides
            self.get_logger().info(f'curtains at {sorted(sides)}')

    def _on_log(self, msg: Log) -> None:
        # Our own warnings quote earlier failures: never evidence.
        if msg.level >= LOG_WARN and msg.name != self.get_name():
            self._nav2_lines.append((self._now(), f'[{msg.name}] {msg.msg}'))

    def _tf_age(self) -> float:
        """Return the age of the newest robot pose (inf: none yet)."""
        p = self._params
        now = self._now()
        try:
            t = self._tf_buffer.lookup_transform(
                p['map_frame'], p['footprint_frame'], Time())
            self._tf_ok_s = now
            return now - Time.from_msg(t.header.stamp).nanoseconds * 1e-9
        except TransformException:
            return float('inf') if self._tf_ok_s is None else \
                now - self._tf_ok_s

    def _track_tf_age(self) -> None:
        """Keep the oldest robot pose seen while a goal is out."""
        age = self._tf_age()
        if self._last_goal is not None:
            self._max_tf_age_s = max(self._max_tf_age_s, age)

    def _clear_costmaps(self) -> None:
        """Ask Nav2 to clear its costmaps; never waits for the answer."""
        for client in self._clear_clients:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())
            else:
                self.get_logger().debug(
                    f'{client.srv_name} not available: costmap not cleared')

    def _report_failure(self, goal: Goal, pose) -> None:
        """Classify a failed goal and record it (overnight plan D2)."""
        p = self._params
        now = self._now()
        lines = tuple(text for t, text in self._nav2_lines
                      if t >= self._goal_served_s)
        reason, evidence = classify(
            FailureEvidence(lines, self._max_tf_age_s,
                            now - self._map_received_s),
            p['tf_stale_s'], p['map_fresh_s'])
        if self._explorer.is_back_goal(goal):
            self._explorer.report(goal, FAILED, pose, reason, now)
            self.get_logger().warn(
                f'goal back to cell {goal.cell} failed: {reason}; the stairs '
                'approach is tried again from here')
            return
        before = self._explorer.retries(goal.cell)
        self._explorer.report(goal, FAILED, pose, reason, now)
        what = f'{goal.kind} goal in cell {goal.cell} failed: {reason} ' \
            f'({evidence[:160]})'
        if goal.kind not in (CELL, FRONTIER):
            self.get_logger().warn(what)
        elif goal.kind == FRONTIER or not self._explorer.retryable(reason):
            self.get_logger().warn(f'{what}; counts against the cell')
        elif goal.kind == CELL and self._explorer.retries(goal.cell) == \
                before:
            self.get_logger().warn(
                f'{what}; retried {before} times already: counts against '
                'the cell')
        else:
            self._clear_costmaps()
            self.get_logger().warn(
                f'{what}; not the cell\'s fault: costmaps cleared, tried '
                'again later')

    def _on_pose_timer(self) -> None:
        self._track_tf_age()
        if not self._map_ready:
            return
        pose = self._pose()
        if pose is None:
            return
        for idx in self._explorer.observe_pose(*pose):
            self.get_logger().info(
                f'cell {idx} passed ({len(self._explorer.book.passed)} '
                f'passed, {len(self._explorer.remaining())} left)')

    # Service

    def _on_next_goal(self, request: NextGoal.Request,
                      response: NextGoal.Response) -> NextGoal.Response:
        if self._last_goal is not None and \
                request.last_outcome != NextGoal.Request.OUTCOME_NONE:
            if request.last_outcome == NextGoal.Request.OUTCOME_REACHED:
                self._explorer.report(self._last_goal, REACHED,
                                      self._pose())
            else:
                self._report_failure(self._last_goal, self._pose())
            self._goal_ended_s = self._now()
        self._last_goal = None
        if self._now() < self._wait_until:
            # Waiting for a back-off: mission control asks every loop
            # period; the full goal search runs at most every wait_recheck_s.
            response.kind = NextGoal.Response.KIND_WAIT
            return response
        age = self._tf_age()
        if self._map_ready and age > self._params['tf_stale_s']:
            # Never start a goal on a stale pose: Nav2 would drive on the
            # old pose (simulation, 2026-11-26: with the pose frozen the
            # controller kept the robot moving for two minutes). Mission
            # control pauses if this lasts next_goal_wait_s.
            response.kind = NextGoal.Response.KIND_WAIT
            if not self._stale_logged:
                self._stale_logged = True
                self.get_logger().warn(
                    f'robot pose {age:.1f} s old: no new goal until it is '
                    'fresh again')
            return response
        if self._stale_logged:
            self._stale_logged = False
            self.get_logger().info('robot pose fresh again')
        self._update_map()
        pose = self._pose()
        if not self._map_ready or pose is None or \
                not self._explorer.can_plan(*pose):
            response.kind = NextGoal.Response.KIND_WAIT
            return response
        goal = self._explorer.next_goal(*pose, now=self._now())
        self._log_rechecked()
        if goal is not None and goal.kind == WAIT:
            response.kind = NextGoal.Response.KIND_WAIT
            self._wait_until = self._now() + self._params['wait_recheck_s']
            if not self._waiting_logged:
                self._waiting_logged = True
                self.get_logger().info(
                    'only goals that failed for another reason than the '
                    'cell are left: waiting for their back-off')
            return response
        self._waiting_logged = False
        if goal is None and self._map_used_s <= self._goal_ended_s:
            response.kind = NextGoal.Response.KIND_WAIT    # await a newer map
            return response
        if goal is None:
            response.kind = NextGoal.Response.KIND_NONE
            facing = self._explorer.final_heading()
            response.heading = float('nan') if facing is None else \
                float(facing)
            left = self._unreached(pose, response)
            counts = (f'{len(self._explorer.book.passed)} cells passed, '
                      f'final cell {self._explorer.final_cell}')
            if left:
                self.get_logger().warn(
                    f'exploration ended short: {counts}; {left}')
            else:
                self.get_logger().info(f'exploration complete: {counts}')
            return response
        self._last_goal = goal
        self._goal_served_s = self._now()
        self._max_tf_age_s = 0.0
        response.kind = KINDS[goal.kind]
        response.goal = self._pose_msg(goal.x, goal.y, goal.yaw)
        response.cell_x, response.cell_y = goal.cell
        if goal.kind == STAIRS:
            response.heading = float(goal.yaw)
            self.get_logger().info(
                f'next goal: line up {goal.cost_m:.1f} m away to cross the '
                f'stairs in cell {goal.cell}')
            return response
        if goal.kind in (TERRAIN, CURTAIN):
            response.heading = float(goal.yaw)
            response.route = [self._pose_msg(x, y, goal.yaw)
                              for x, y in goal.route]
            what = f'cross the terrain cell {goal.cell}' \
                if goal.kind == TERRAIN else \
                f'push through the curtain {goal.door[1]}'
            self.get_logger().info(
                f'next goal: line up {goal.cost_m:.1f} m away to {what} '
                f'({len(goal.route) - 1} straight legs)')
            return response
        if self._explorer.is_back_goal(goal):
            self.get_logger().info(
                f'next goal: back to cell {goal.cell}, {goal.cost_m:.1f} m '
                'away, before the stairs approach is tried again from there')
            return response
        self.get_logger().info(
            f'next goal: {goal.kind} in cell {goal.cell}, '
            f'{goal.cost_m:.1f} m away')
        if goal.kind == FINAL:
            left = self._unreached(pose, response, skip=goal.cell)
            if left:
                self.get_logger().warn(f'heading to the final cell; {left}')
        return response

    def _on_retry_written_off(self, request: Trigger.Request,
                              response: Trigger.Response) -> Trigger.Response:
        """Give the written-off cells another round (operator's go)."""
        cells = self._explorer.retry_written_off()
        self._last_rechecked = frozenset()
        response.success = True
        response.message = f'written-off cells cleared: {cells}'
        self.get_logger().warn(
            f'operator retry: written-off cells {cells} and the final cell '
            'get their attempts back')
        return response

    def _log_rechecked(self) -> None:
        done = self._explorer.rechecked()
        new = done - self._last_rechecked
        if new:
            self.get_logger().warn(
                f'written-off cells {sorted(new)} tried once more: the map '
                'reaches them')
        self._last_rechecked = done

    def _unreached(self, pose: Tuple[float, float],
                   response: NextGoal.Response, skip=None) -> str:
        """Fill the response's unreached cells; return them as text."""
        left = [(cell, why) for cell, why in self._explorer.unreached(*pose)
                if cell != skip]
        response.unreached_cells = [int(v) for cell, _ in left for v in cell]
        if not left:
            return ''
        return f'{len(left)} cells seen but not reached: ' + \
            ', '.join(f'{cell} {why}' for cell, why in left)

    def _pose_msg(self, x: float, y: float, yaw: float) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = self._params['map_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        qx, qy, qz, qw = quat_from_rpy(0.0, 0.0, yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    # Debug markers

    def _publish_markers(self) -> None:
        ex = self._explorer
        arena_frame = self._params['arena_frame']
        out = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        cells = Marker()
        cells.header.frame_id = arena_frame
        cells.ns, cells.id, cells.type = 'cells', 0, Marker.CUBE_LIST
        cells.scale.x = cells.scale.y = self._pitch * 0.8
        cells.scale.z = 0.02
        cells.pose.orientation.w = 1.0
        cells.lifetime = Duration()
        for idx, goal in ex.book.goals.items():
            if not ex.book.is_cell(idx) or not ex.allowed(idx):
                continue
            x, y = cell_centre(idx, self._pitch)
            cells.points.append(Point(x=x, y=y, z=0.0))
            if idx in ex.book.passed:
                cells.colors.append(GREEN)
            elif idx in ex.book.blocked or goal is None:
                cells.colors.append(RED)
            else:
                cells.colors.append(YELLOW)
        # Terrain cells are no goals; they are passed by being crossed.
        for idx in sorted(ex.terrain_cells):
            x, y = cell_centre(idx, self._pitch)
            cells.points.append(Point(x=x, y=y, z=0.0))
            cells.colors.append(GREEN if ex.terrain_crossed(idx) else YELLOW)
        out.markers.append(cells)
        if ex.model is not None:
            lines = Marker()
            lines.header.frame_id = arena_frame
            lines.ns, lines.id, lines.type = 'openings', 1, Marker.LINE_LIST
            lines.scale.x = 0.06
            lines.pose.orientation.w = 1.0
            lines.color = BLUE if ex.model.opening else RED
            for key in ex.model.exclusions():
                (x1, y1), (x2, y2) = side_segment(key, self._pitch)
                lines.points += [Point(x=x1, y=y1, z=0.1),
                                 Point(x=x2, y=y2, z=0.1)]
            out.markers.append(lines)
        if ex.final_cell is not None:
            text = Marker()
            text.header.frame_id = arena_frame
            text.ns, text.id, text.type = 'final', 2, Marker.TEXT_VIEW_FACING
            x, y = cell_centre(ex.final_cell, self._pitch)
            text.pose.position.x, text.pose.position.y = x, y
            text.pose.position.z = 0.3
            text.pose.orientation.w = 1.0
            text.scale.z = 0.25
            text.color = BLUE
            text.text = 'FINAL'
            out.markers.append(text)
        self._markers.publish(out)


def main(args=None) -> None:
    """Run the exploration node."""
    run(ExplorationNode, args)


if __name__ == '__main__':
    main()
