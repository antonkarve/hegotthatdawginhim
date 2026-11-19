#!/usr/bin/env python3
"""
Height of base_link above the floor, from a lidar bag of a still robot.

P2 task 5.2 (plan Q1). Reads base_link -> lidar frame from /tf_static,
moves a subsample of the scans into base_link, fits the floor plane below
the robot, and prints the base height and the body's tilt. The robot must
stand still on flat floor with nothing close to it.

Usage (workspace sourced):
  python3 tools/floor_height.py ~/bags/p2_floor_<date>
"""

import argparse
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

from lite3_perception.core.geometry import fit_floor_plane
from lite3_perception.core.projection import apply, make_transform
from lite3_perception.nodes.lidar_fusion_node import cloud_xyz


def _reader(bag: str, topics):
    info = rosbag2_py.Info().read_metadata(bag, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    return reader


def main() -> int:
    """Print the base height; exit 1 if the bag has no usable data."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--cloud-topic', default='/livox/points')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--every', type=int, default=5,
                        help='use every Nth scan')
    parser.add_argument('--max-scans', type=int, default=0,
                        help='stop after this many scans used (0: all)')
    parser.add_argument('--max-tilt', type=float, default=15.0,
                        help='floor tilt allowed in base_link (deg)')
    parser.add_argument('--min-radius', type=float, default=0.6,
                        help='ignore points closer than this, e.g. the '
                        'robot\'s own legs (m)')
    parser.add_argument('--planes', type=int, default=3,
                        help='horizontal planes to list')
    parser.add_argument('--min-points', type=int, default=200,
                        help='points a plane needs to be listed')
    parser.add_argument('--max-radius', type=float, default=3.0,
                        help='floor points within this horizontal radius (m)')
    args = parser.parse_args()

    t_base_lidar, lidar_frame = None, None
    scans = []
    reader = _reader(args.bag, ['/tf_static', args.cloud_topic])
    n = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/tf_static':
            for tf in deserialize_message(data, TFMessage).transforms:
                if tf.header.frame_id == args.base_frame:
                    t, q = tf.transform.translation, tf.transform.rotation
                    if tf.child_frame_id.startswith('livox'):
                        t_base_lidar = make_transform([t.x, t.y, t.z],
                                                      [q.x, q.y, q.z, q.w])
                        lidar_frame = tf.child_frame_id
            continue
        if n % args.every == 0:
            msg = deserialize_message(data, PointCloud2)
            scans.append((msg.header.frame_id, cloud_xyz(msg)))
            if args.max_scans and len(scans) >= args.max_scans:
                break
        n += 1
    if t_base_lidar is None:
        print(f'no {args.base_frame} -> livox* transform in /tf_static',
              file=sys.stderr)
        return 1
    pts = [p for frame, p in scans if frame == lidar_frame]
    if not pts:
        print(f'no {args.cloud_topic} scans in {lidar_frame}', file=sys.stderr)
        return 1
    cloud = apply(t_base_lidar, np.vstack(pts))
    radius = np.hypot(cloud[:, 0], cloud[:, 1])
    below = cloud[(cloud[:, 2] < -0.02) & (cloud[:, 2] > -1.5)
                  & (radius > args.min_radius) & (radius < args.max_radius)]
    print(f'{args.bag}: {len(scans)} scans used, {below.shape[0]} candidate '
          f'points below {args.base_frame}')
    print(f'{lidar_frame} in {args.base_frame}: '
          f'{np.round(t_base_lidar[:3, 3], 3).tolist()}')
    # The floor is normally the lowest well-supported horizontal plane, but
    # tables, steps or the robot's body can also be horizontal, so the main
    # planes are listed for a check against the tape measurement.
    planes = []
    rest = below
    for _ in range(args.planes):
        fit = fit_floor_plane(rest, max_tilt_deg=args.max_tilt)
        if fit is None or fit[2] < args.min_points:
            break
        normal, d, count = fit
        planes.append((-d, count, normal))
        rest = rest[np.abs(rest @ normal - d) >= 0.03]
    if not planes:
        print('no horizontal plane found', file=sys.stderr)
        return 1
    print(f'horizontal planes (height of {args.base_frame} above each):')
    for height, count, normal in sorted(planes, key=lambda p: -p[0]):
        tilt = math.degrees(math.acos(min(1.0, abs(normal[2]))))
        print(f'  base_height_m {height:.3f}  points {count:6d}  '
              f'tilt {tilt:.1f} deg')
    lowest = max(planes, key=lambda p: p[0])
    print(f'lowest plane (usually the floor): base_height_m {lowest[0]:.3f}. '
          'Check it against the tape measurement.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
