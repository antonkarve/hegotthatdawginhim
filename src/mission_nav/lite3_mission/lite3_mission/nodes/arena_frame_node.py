"""
Arena frame node (docs/SPEC.md 6.1; PLAN_P3_MISSION_NAV.md task 2).

Waits until the robot is stationary and map -> base_footprint is available,
then publishes the static map -> arena transform once (yaw only). The robot
must stand on the organiser-marked start pose when this node starts.

With refine_from_walls (owner, 2026-11-21; docs/SPEC.md 6.1 change
proposed), it first waits up to refine_wait_s for a SLAM map with enough
walls around the start, and snaps the frame to them (core/arena_frame.py,
refine_arena_frame); otherwise it publishes the start pose as before.

Each bring-up must start clean (owner, 2026-11-26; run6 showed pose data
left from a stack brought up elsewhere). The frame is taken afresh by every
start of this node, and it reports, as errors, anything that would bring an
earlier frame back: another map -> arena on /tf_static (an earlier stack
still running, or a bag playing on this domain), and a second node of this
stack's names in the graph.
"""

import math
from typing import Optional

from geometry_msgs.msg import TransformStamped
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.pose_speed import PoseSpeed
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, STRING, STRING_ARRAY, declare_typed)
from lite3_mission_nav_common.spin import run
from lite3_mission_nav_common.stillness import StoppedDetector
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy)
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from lite3_mission.core.arena_frame import (
    arena_from_start_pose, duplicated_nodes, refine_arena_frame,
    RefineParams, same_frame)
from lite3_mission.core.cells import load_cell_pitch
from lite3_mission.core.frames import quat_from_rpy
from lite3_mission.core.grid import Grid, GridThresholds, Transform2D
from lite3_mission.nodes.tf_util import lookup_2d

ODOM_QUEUE_DEPTH = 10
# As tf2_ros's static broadcaster, so every latched publisher is heard.
TF_STATIC_QOS = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST,
                           reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ArenaFrameNode(Node):
    """Publishes map -> arena once at start-up."""

    def __init__(self) -> None:
        super().__init__('arena_frame')
        self._params = declare_typed(self, {
            'map_frame': STRING,
            'footprint_frame': STRING,
            'arena_frame': STRING,
            'odom_topic': STRING,
            'map_topic': STRING,
            'arena_yaml_path': STRING,
            'stationary_speed_mps': DOUBLE,
            'stationary_hold_s': DOUBLE,
            'stationary_max_age_s': DOUBLE,
            'arena_wait_timeout_s': DOUBLE,
            'check_rate_hz': DOUBLE,
            'odom_speed_window_s': DOUBLE,
            'occupied_min': INTEGER,
            'refine_from_walls': BOOL,
            'refine_wait_s': DOUBLE,
            'refine_radius_m': DOUBLE,
            'refine_max_yaw_deg': DOUBLE,
            'refine_max_shift_m': DOUBLE,
            'refine_min_points': INTEGER,
            'residual_check_s': DOUBLE,
            'residual_tol_m': DOUBLE,
            'residual_tol_deg': DOUBLE,
            'stack_nodes': STRING_ARRAY,
        })
        p = self._params
        if p['check_rate_hz'] <= 0.0:
            raise ValueError('check_rate_hz must be positive')
        if not p['arena_yaml_path']:
            raise ValueError('arena_yaml_path is empty (set by the launch)')
        self._refine = RefineParams(
            pitch=load_cell_pitch(p['arena_yaml_path']),
            radius_m=p['refine_radius_m'],
            max_yaw_rad=math.radians(p['refine_max_yaw_deg']),
            max_shift_m=p['refine_max_shift_m'],
            min_points=p['refine_min_points'])
        self._thresholds = GridThresholds(occupied_min=p['occupied_min'])
        self._detector = StoppedDetector(
            p['stationary_speed_mps'], p['stationary_hold_s'],
            p['stationary_max_age_s'])
        self._pose_speed = PoseSpeed(p['odom_speed_window_s'])
        self._stationary = False
        self._published = False
        self._first_check: Optional[float] = None   # set once the clock runs
        self._start_pose: Optional[Transform2D] = None
        self._start_pose_t = 0.0
        self._map: Optional[OccupancyGrid] = None
        self._warned = False
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._broadcaster = StaticTransformBroadcaster(self)
        self._ours: Optional[Transform2D] = None
        self._foreign_seen = set()          # foreign frames already reported
        self._graph_checked = False
        self._tf_static_sub = self.create_subscription(
            TFMessage, '/tf_static', self._on_tf_static, TF_STATIC_QOS)
        self._odom_sub = self.create_subscription(
            Odometry, p['odom_topic'], self._on_odom, ODOM_QUEUE_DEPTH)
        if p['refine_from_walls']:
            self._map_sub = self.create_subscription(
                OccupancyGrid, p['map_topic'], self._on_map,
                contract_qos.LATCHED)
        self._timer = self.create_timer(1.0 / p['check_rate_hz'],
                                        self._check)
        self.get_logger().info(
            'arena_frame waiting for a stationary robot'
            + (' (then the walls)' if p['refine_from_walls'] else ''))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        # Speed from pose change: the robot's odometry twist holds its last
        # value when it stops (robot session 2026-11-20).
        t = self._now()
        p = msg.pose.pose.position
        speed = self._pose_speed.update(t, p.x, p.y)
        if speed is not None:
            self._detector.update(t, speed)
            self._stationary = self._detector.stopped(t)

    def _on_tf_static(self, msg: TFMessage) -> None:
        p = self._params
        for t in msg.transforms:
            if t.header.frame_id != p['map_frame'] or \
                    t.child_frame_id != p['arena_frame']:
                continue
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            seen = Transform2D(t.transform.translation.x,
                               t.transform.translation.y, yaw)
            if self._ours is not None and same_frame(
                    seen, self._ours, p['residual_tol_m'],
                    math.radians(p['residual_tol_deg'])):
                continue                    # our own
            key = (round(seen.x, 2), round(seen.y, 2), round(yaw, 2))
            if key in self._foreign_seen:
                continue
            self._foreign_seen.add(key)
            self.get_logger().error(
                f'another {p["map_frame"]} -> {p["arena_frame"]} on '
                f'/tf_static (x {seen.x:.3f} y {seen.y:.3f} yaw '
                f'{math.degrees(yaw):.1f} deg'
                + ('' if self._ours is None else
                   f'; ours x {self._ours.x:.3f} y {self._ours.y:.3f} yaw '
                   f'{math.degrees(self._ours.yaw):.1f} deg')
                + '): an earlier stack still running or a bag playing on '
                'this domain; the cell grid is not reliable. Stop it and '
                'restart the stack')

    def _check_graph(self, waited: float) -> None:
        p = self._params
        if self._graph_checked or waited < p['residual_check_s']:
            return
        self._graph_checked = True
        twice = duplicated_nodes(self.get_node_names(), p['stack_nodes'])
        if twice:
            self.get_logger().error(
                f'nodes running twice on this domain: {", ".join(twice)}: '
                'an earlier bring-up was not shut down (or another stack '
                'shares the domain); map and arena frame would mix. Stop '
                'every stack and bring up again')

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    def _lookup(self) -> Optional[Transform2D]:
        p = self._params
        t = lookup_2d(self._tf_buffer, p['map_frame'], p['footprint_frame'])
        return None if t is None else arena_from_start_pose(t.x, t.y, t.yaw)

    def _wall_points(self) -> np.ndarray:
        m = self._map
        grid = Grid.from_flat(m.info.width, m.info.height, m.info.resolution,
                              m.info.origin.position.x,
                              m.info.origin.position.y, m.data)
        r, c = np.nonzero(grid.occupied(self._thresholds))
        x, y = grid.to_world(r, c)
        return np.column_stack([x, y])

    def _check(self) -> None:
        if self._published:
            # Published before the graph check was due: finish it, then stop.
            self._check_graph(self._now() - self._first_check)
            if self._graph_checked:
                self._timer.cancel()
            return
        p = self._params
        now = self._now()
        if now <= 0.0:
            return                          # sim time: no /clock yet
        if self._first_check is None:
            self._first_check = now
        self._check_graph(now - self._first_check)
        if self._start_pose is None:
            start = self._lookup() if self._stationary else None
            if start is None:
                waited = now - self._first_check
                if waited > p['arena_wait_timeout_s'] and not self._warned:
                    self._warned = True
                    self.get_logger().error(
                        f'no arena frame after {waited:.0f} s: robot moving '
                        f'or {p["map_frame"]} -> {p["footprint_frame"]} '
                        'missing')
                return
            self._start_pose, self._start_pose_t = start, now
        if not p['refine_from_walls']:
            self._publish(self._start_pose, 'start pose (refinement off)')
            return
        if self._map is not None:
            tf, info = refine_arena_frame(
                self._wall_points(), self._start_pose, self._refine,
                self._map.info.resolution)
            if info['yaw_applied'] or info['shift_applied'] or \
                    now - self._start_pose_t >= p['refine_wait_s']:
                self._publish(tf, f'refined to the walls: {self._fmt(info)}')
                return
        if now - self._start_pose_t >= p['refine_wait_s']:
            self._publish(self._start_pose,
                          f'start pose (no usable map within '
                          f'{p["refine_wait_s"]:.0f} s)')

    @staticmethod
    def _fmt(info) -> str:
        parts = []
        if 'reason' in info:
            parts.append(str(info['reason']))
        if 'yaw_correction_deg' in info:
            parts.append(f'yaw {info["yaw_correction_deg"]:+.1f} deg '
                         f'{"applied" if info["yaw_applied"] else "NOT applied (over limit)"}')
        if 'shift_m' in info:
            du, dv = info['shift_m']
            parts.append(f'shift ({du:+.2f}, {dv:+.2f}) m '
                         f'{"applied" if info["shift_applied"] else "NOT applied (over limit)"}')
        return '; '.join(parts) or 'no change'

    def _publish(self, tf: Transform2D, how: str) -> None:
        p = self._params
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = p['map_frame']
        msg.child_frame_id = p['arena_frame']
        msg.transform.translation.x = tf.x
        msg.transform.translation.y = tf.y
        qx, qy, qz, qw = quat_from_rpy(0.0, 0.0, tf.yaw)
        msg.transform.rotation.x = qx
        msg.transform.rotation.y = qy
        msg.transform.rotation.z = qz
        msg.transform.rotation.w = qw
        self._ours = tf
        self._broadcaster.sendTransform(msg)
        self._published = True
        if self._graph_checked:
            self._timer.cancel()
        self.get_logger().info(
            f'arena frame published: x {tf.x:.3f} y {tf.y:.3f} '
            f'yaw {math.degrees(tf.yaw):.1f} deg in {p["map_frame"]}; {how}')


def main(args=None) -> None:
    """Run the arena frame node."""
    run(ArenaFrameNode, args)


if __name__ == '__main__':
    main()
