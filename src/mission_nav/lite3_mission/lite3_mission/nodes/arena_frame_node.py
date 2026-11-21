"""
Arena frame node (docs/SPEC.md 6.1; PLAN_P3_MISSION_NAV.md task 2).

Waits until the robot is stationary and map -> base_footprint is available,
then publishes the static map -> arena transform once (yaw only). The robot
must stand on the organiser-marked start pose when this node starts.

With refine_from_walls (owner, 2026-11-21; docs/SPEC.md 6.1 change
proposed), it first waits up to refine_wait_s for a SLAM map with enough
walls around the start, and snaps the frame to them (core/arena_frame.py,
refine_arena_frame); otherwise it publishes the start pose as before.
"""

import math
from typing import Optional

from geometry_msgs.msg import TransformStamped
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.pose_speed import PoseSpeed
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (
    Buffer, StaticTransformBroadcaster, TransformException, TransformListener)

from lite3_mission.core.arena_frame import (
    arena_from_start_pose, refine_arena_frame, RefineParams,
    StationaryDetector)
from lite3_mission.core.cells import load_cell_pitch
from lite3_mission.core.frames import quat_from_rpy, rpy_from_quat
from lite3_mission.core.grid import Grid, GridThresholds, Transform2D

ODOM_QUEUE_DEPTH = 10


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
        self._detector = StationaryDetector(
            p['stationary_speed_mps'], p['stationary_hold_s'])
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
            self._stationary = self._detector.update(t, speed)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    def _lookup(self) -> Optional[Transform2D]:
        p = self._params
        try:
            t = self._tf_buffer.lookup_transform(
                p['map_frame'], p['footprint_frame'], Time())
        except TransformException:
            return None
        q = t.transform.rotation
        _, _, yaw = rpy_from_quat((q.x, q.y, q.z, q.w))
        return arena_from_start_pose(t.transform.translation.x,
                                     t.transform.translation.y, yaw)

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
            return
        p = self._params
        now = self._now()
        if now <= 0.0:
            return                          # sim time: no /clock yet
        if self._first_check is None:
            self._first_check = now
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
        self._broadcaster.sendTransform(msg)
        self._published = True
        self._timer.cancel()
        self.get_logger().info(
            f'arena frame published: x {tf.x:.3f} y {tf.y:.3f} '
            f'yaw {math.degrees(tf.yaw):.1f} deg in {p["map_frame"]}; {how}')


def main(args=None) -> None:
    """Run the arena frame node."""
    run(ArenaFrameNode, args)


if __name__ == '__main__':
    main()
