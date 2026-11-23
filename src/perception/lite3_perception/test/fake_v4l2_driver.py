#!/usr/bin/env python3
"""
Stand-in for v4l2_camera_node in test_side_camera_supervisor_node.py.

Publishes camera_info (in its remapped namespace) at 20 Hz. Each start
reads the next line of $FAKE_DRIVER_DIR/<side>.modes, where <side> is the
namespace without '/cam_' (the last line repeats):
  ok              publish until stopped
  hang <s>        stop publishing after <s> s, stay alive
  stubborn <s>    as hang, and ignore SIGINT
  exit <s>        exit after <s> s
Every start appends its pid to $FAKE_DRIVER_DIR/<side>.pids.
"""

import os
import signal
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo


def _mode(side: str) -> tuple:
    folder = os.environ['FAKE_DRIVER_DIR']
    with open(os.path.join(folder, f'{side}.pids'), 'a+') as f:
        f.seek(0)
        start = len(f.read().split())
        f.write(f'{os.getpid()}\n')
    with open(os.path.join(folder, f'{side}.modes')) as f:
        lines = [ln.split() for ln in f if ln.strip()]
    words = lines[min(start, len(lines) - 1)]
    return words[0], float(words[1]) if len(words) > 1 else 0.0


def main() -> None:
    """Run the fake driver."""
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('v4l2_camera')
    side = node.get_namespace().rsplit('_', 1)[-1]
    mode, after = _mode(side)
    if mode == 'stubborn':
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    pub = node.create_publisher(CameraInfo, 'camera_info',
                                qos_profile_sensor_data)
    start = time.monotonic()
    try:
        while rclpy.ok():
            elapsed = time.monotonic() - start
            if mode == 'exit' and elapsed > after:
                break
            if mode == 'ok' or elapsed <= after:
                pub.publish(CameraInfo())
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
