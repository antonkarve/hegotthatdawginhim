"""
Arena frame node (docs/SPEC.md 6.1; PLAN_P3_MISSION_NAV.md task 2).

Waits until the robot is stationary and map -> base_footprint is available,
then publishes the static map -> arena transform once (yaw only). The robot
must stand on the organiser-marked start pose when this node starts.
"""

import math
from typing import Optional

from geometry_msgs.msg import TransformStamped
from lite3_mission_nav_common.pose_speed import PoseSpeed
from lite3_mission_nav_common.ros_params import DOUBLE, STRING, declare_typed
from lite3_mission_nav_common.spin import run
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (
    Buffer, StaticTransformBroadcaster, TransformException, TransformListener)

from lite3_mission.core.arena_frame import (
    StationaryDetector, arena_from_start_pose)
from lite3_mission.core.frames import quat_from_rpy, rpy_from_quat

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
            'stationary_speed_mps': DOUBLE,
            'stationary_hold_s': DOUBLE,
            'arena_wait_timeout_s': DOUBLE,
            'check_rate_hz': DOUBLE,
            'odom_speed_window_s': DOUBLE,
        })
        p = self._params
        if p['check_rate_hz'] <= 0.0:
            raise ValueError('check_rate_hz must be positive')
        self._detector = StationaryDetector(
            p['stationary_speed_mps'], p['stationary_hold_s'])
        self._pose_speed = PoseSpeed(p['odom_speed_window_s'])
        self._stationary = False
        self._published = False
        self._start = self.get_clock().now()
        self._warned = False
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._broadcaster = StaticTransformBroadcaster(self)
        self._odom_sub = self.create_subscription(
            Odometry, p['odom_topic'], self._on_odom, ODOM_QUEUE_DEPTH)
        self._timer = self.create_timer(1.0 / p['check_rate_hz'],
                                        self._check)
        self.get_logger().info('arena_frame waiting for a stationary robot')

    def _on_odom(self, msg: Odometry) -> None:
        # Speed from pose change: the robot's odometry twist holds its last
        # value when it stops (robot session 2026-11-20).
        t = self.get_clock().now().nanoseconds * 1e-9
        p = msg.pose.pose.position
        speed = self._pose_speed.update(t, p.x, p.y)
        if speed is not None:
            self._stationary = self._detector.update(t, speed)

    def _lookup(self) -> Optional[TransformStamped]:
        p = self._params
        try:
            return self._tf_buffer.lookup_transform(
                p['map_frame'], p['footprint_frame'], Time())
        except TransformException:
            return None

    def _check(self) -> None:
        if self._published:
            return
        p = self._params
        waited = (self.get_clock().now() - self._start).nanoseconds * 1e-9
        start = self._lookup() if self._stationary else None
        if start is None:
            if waited > p['arena_wait_timeout_s'] and not self._warned:
                self._warned = True
                self.get_logger().error(
                    f'no arena frame after {waited:.0f} s: robot moving or '
                    f'{p["map_frame"]} -> {p["footprint_frame"]} missing')
            return
        q = start.transform.rotation
        _, _, yaw = rpy_from_quat((q.x, q.y, q.z, q.w))
        tf = arena_from_start_pose(start.transform.translation.x,
                                   start.transform.translation.y, yaw)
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
            f'yaw {math.degrees(tf.yaw):.1f} deg in {p["map_frame"]}')


def main(args=None) -> None:
    """Run the arena frame node."""
    run(ArenaFrameNode, args)


if __name__ == '__main__':
    main()
