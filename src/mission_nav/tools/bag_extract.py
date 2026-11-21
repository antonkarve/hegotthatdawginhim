#!/usr/bin/env python3
"""
Extract robot signals from a rosbag2 into a compact .npz for analysis.

Usage:
    python3 bag_extract.py <bag_dir> <out.npz>

One pass over the bag; every series is keyed by the bag receive time (s),
since the robot's own topics are stamped with a different clock
(SPEC_MISSION_NAV.md 2.11). Topics that are missing are skipped.

Series written (prefix, columns):
- leg:    t, x, y, z, yaw, vx, vy, wz         (/leg_odom2)
- imu:    t, roll, pitch, yaw, wx, wy, wz     (/imu/data)
- stick:  t, lx, ly, az                       (/handle_state, Twist)
- cmd:    t, lx, ly, az                       (/cmd_vel)
- code:   t, cmd_code                         (/simple_cmd)
- joint:  t, mean |velocity| over all joints  (/joint_states)
"""

import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def _rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                      1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return roll, pitch, _yaw(q)


def _leg(m):
    p, tw = m.pose.pose.position, m.twist.twist
    return (p.x, p.y, p.z, _yaw(m.pose.pose.orientation),
            tw.linear.x, tw.linear.y, tw.angular.z)


def _imu(m):
    w = m.angular_velocity
    return (*_rpy(m.orientation), w.x, w.y, w.z)


def _twist(m):
    return (m.linear.x, m.linear.y, m.angular.z)


def _joint(m):
    v = list(m.velocity)
    return (sum(abs(x) for x in v) / len(v) if v else 0.0,)


SERIES = {
    '/leg_odom2': ('leg', _leg),
    '/imu/data': ('imu', _imu),
    '/handle_state': ('stick', _twist),
    '/cmd_vel': ('cmd', _twist),
    '/simple_cmd': ('code', lambda m: (float(m.cmd_code),)),
    '/joint_states': ('joint', _joint),
}


def extract(bag: str) -> dict:
    """Return {prefix: array of rows [t, ...]} for the topics present."""
    reader = rosbag2_py.SequentialReader()
    meta = rosbag2_py.Info().read_metadata(bag, '')
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=meta.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = [t for t in SERIES if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    classes = {t: get_message(types[t]) for t in topics}
    rows = {SERIES[t][0]: [] for t in topics}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        prefix, fn = SERIES[topic]
        rows[prefix].append((t_ns * 1e-9, *fn(deserialize_message(
            data, classes[topic]))))
    return {k: np.asarray(v, dtype=float) for k, v in rows.items() if v}


def main() -> int:
    """Extract and save."""
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    series = extract(sys.argv[1])
    np.savez_compressed(sys.argv[2], **series)
    for k, v in series.items():
        span = v[-1, 0] - v[0, 0] if len(v) > 1 else 0.0
        print(f'{k:6s} {len(v):7d} rows, {len(v) / max(span, 1e-9):6.1f} Hz')
    return 0


if __name__ == '__main__':
    sys.exit(main())
