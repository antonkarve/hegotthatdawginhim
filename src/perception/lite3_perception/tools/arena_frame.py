#!/usr/bin/env python3
"""
Stand-in map -> arena publisher, for tests and bags only (P2 plan Q1).

docs/SPEC.md 6.1 gives this transform to mission_nav; until its node runs,
this tool takes it from the robot standing still on the start pose: it looks
up map -> base_link once, keeps the yaw, puts z = 0 on the floor at
--base-height below base_link, and publishes the static map -> arena. It is
not part of perception.launch.py.

Usage (workspace sourced; robot standing on the start pose):
  python3 tools/arena_frame.py --base-height 0.30
  python3 tools/arena_frame.py --base-height 0.30 --ros-args -p use_sim_time:=true
"""

import argparse
import sys

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import (Buffer, StaticTransformBroadcaster, TransformException,
                     TransformListener)

from lite3_perception.core.projection import (
    floor_frame, make_transform, matrix_quaternion)


def main() -> int:
    """Publish map -> arena once map -> base_link is known."""
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--base-height', type=float, required=True,
                        help='standing base_link height above the floor (m)')
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--arena-frame', default='arena')
    args = parser.parse_args(argv)

    rclpy.init()
    node = rclpy.create_node('arena_frame')
    buffer = Buffer()
    TransformListener(buffer, node)
    broadcaster = StaticTransformBroadcaster(node)
    done = []

    def try_publish():
        if done:
            return
        try:
            tf = buffer.lookup_transform(args.map_frame, args.base_frame,
                                         Time())
        except TransformException as e:
            node.get_logger().info(
                f'waiting for {args.map_frame} -> {args.base_frame}: {e}',
                throttle_duration_sec=5.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        arena = floor_frame(make_transform([t.x, t.y, t.z],
                                           [q.x, q.y, q.z, q.w]),
                            args.base_height)
        out = TransformStamped()
        out.header.stamp = tf.header.stamp
        out.header.frame_id = args.map_frame
        out.child_frame_id = args.arena_frame
        (out.transform.translation.x, out.transform.translation.y,
         out.transform.translation.z) = (float(v) for v in arena[:3, 3])
        (out.transform.rotation.x, out.transform.rotation.y,
         out.transform.rotation.z,
         out.transform.rotation.w) = matrix_quaternion(arena[:3, :3])
        broadcaster.sendTransform(out)
        done.append(True)
        node.get_logger().info(
            f'published {args.map_frame} -> {args.arena_frame}: '
            f'translation {[round(float(v), 3) for v in arena[:3, 3]]}, '
            f'base height {args.base_height} m. Keep this running.')

    node.create_timer(0.5, try_publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
