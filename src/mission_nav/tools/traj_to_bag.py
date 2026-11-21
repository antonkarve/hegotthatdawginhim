#!/usr/bin/env python3
"""
Copy a bag, replacing leg odometry with odometry from a lidar trajectory.

Usage:
    python3 traj_to_bag.py <in_bag> <lidar_traj.npz> <out_bag> [--rate 50]

Writes every topic of <in_bag> except /leg_odom2 and /leg_odom, plus a
/leg_odom2 (nav_msgs/Odometry) built from the trajectory of lidar_odom.py,
interpolated to --rate Hz. Its stamps are on the robot clock, like the real
topic (receive time minus the median offset of /imu/data), so odom_bridge
pairs it with the IMU as usual. Twist is the body-frame velocity from the
trajectory. Use it to replay the P1 pipeline (odom_bridge, height slice,
slam_toolbox) with lidar odometry in place of the AI gait's leg odometry.
"""

import argparse
import math
import sys

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py
from sensor_msgs.msg import Imu

REPLACED = ('/leg_odom2', '/leg_odom')


def _reader(uri: str):
    meta = rosbag2_py.Info().read_metadata(uri, '')
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri,
                                     storage_id=meta.storage_identifier),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    return r


def imu_offset(uri: str) -> float:
    """Return the median of receive time minus header stamp of /imu/data."""
    r = _reader(uri)
    r.set_filter(rosbag2_py.StorageFilter(topics=['/imu/data']))
    d = []
    while r.has_next() and len(d) < 5000:
        _, data, tn = r.read_next()
        m = deserialize_message(data, Imu)
        d.append(tn * 1e-9 - (m.header.stamp.sec +
                              m.header.stamp.nanosec * 1e-9))
    if not d:
        raise RuntimeError('no /imu/data in the bag')
    return float(np.median(d))


def odom_messages(traj: dict, rate: float, offset: float):
    """Yield (receive_ns, Odometry) along the trajectory."""
    t, x, y = traj['t'], traj['x'], traj['y']
    yaw = np.unwrap(traj['yaw'])
    ts = np.arange(t[0], t[-1], 1.0 / rate)
    xs, ys, yws = (np.interp(ts, t, v) for v in (x, y, yaw))
    h = 0.1
    for i, tt in enumerate(ts):
        vx_w = (np.interp(tt + h, t, x) - np.interp(tt - h, t, x)) / (2 * h)
        vy_w = (np.interp(tt + h, t, y) - np.interp(tt - h, t, y)) / (2 * h)
        wz = (np.interp(tt + h, t, yaw) - np.interp(tt - h, t, yaw)) / (2 * h)
        c, s = math.cos(yws[i]), math.sin(yws[i])
        m = Odometry()
        st = tt - offset
        m.header.stamp.sec = int(st)
        m.header.stamp.nanosec = int(round((st - int(st)) * 1e9)) % 10**9
        m.pose.pose.position.x = float(xs[i])
        m.pose.pose.position.y = float(ys[i])
        m.pose.pose.position.z = 0.30
        m.pose.pose.orientation.z = math.sin(yws[i] / 2)
        m.pose.pose.orientation.w = math.cos(yws[i] / 2)
        m.twist.twist.linear.x = c * vx_w + s * vy_w
        m.twist.twist.linear.y = -s * vx_w + c * vy_w
        m.twist.twist.angular.z = float(wz)
        yield int(round(tt * 1e9)), m


def main() -> int:
    """Write the new bag."""
    ap = argparse.ArgumentParser()
    ap.add_argument('in_bag')
    ap.add_argument('traj')
    ap.add_argument('out_bag')
    ap.add_argument('--rate', type=float, default=50.0)
    a = ap.parse_args()
    offset = imu_offset(a.in_bag)
    reader = _reader(a.in_bag)
    topics = [tm for tm in reader.get_all_topics_and_types()
              if tm.name not in REPLACED]
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=a.out_bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for tm in topics:
        # Keep the recorded QoS: /tf_static must replay transient local, or
        # TF listeners reject it and the lidar mount transform is missing.
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=tm.name, type=tm.type, serialization_format='cdr',
            offered_qos_profiles=tm.offered_qos_profiles))
    writer.create_topic(rosbag2_py.TopicMetadata(
        name='/leg_odom2', type='nav_msgs/msg/Odometry',
        serialization_format='cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(
        topics=[tm.name for tm in topics]))
    odom = odom_messages(np.load(a.traj), a.rate, offset)
    pending = next(odom, None)
    n_copy = n_odom = 0
    while reader.has_next():
        name, data, tn = reader.read_next()
        while pending is not None and pending[0] <= tn:
            writer.write('/leg_odom2', serialize_message(pending[1]),
                         pending[0])
            n_odom += 1
            pending = next(odom, None)
        writer.write(name, data, tn)
        n_copy += 1
    while pending is not None:
        writer.write('/leg_odom2', serialize_message(pending[1]), pending[0])
        n_odom += 1
        pending = next(odom, None)
    del writer
    print(f'robot clock offset {offset:.3f} s; copied {n_copy} messages, '
          f'wrote {n_odom} odometry messages')
    return 0


if __name__ == '__main__':
    sys.exit(main())
