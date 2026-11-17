#!/usr/bin/env python3
"""
Print the mean brightness of each side camera once a second (P1 H1).

Cover one lens: its value drops sharply and the other side's does not, which
shows which device is on which side. Stop with Ctrl-C.

Usage (workspace sourced):
  python3 tools/side_check.py [--topics /cam_left/image_raw /cam_right/image_raw]
"""

import argparse
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

PRINT_PERIOD_S = 1.0


def main() -> None:
    """Subscribe and print brightness until Ctrl-C."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--topics', nargs='+',
                        default=['/cam_left/image_raw', '/cam_right/image_raw'])
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('side_check')
    last = {}

    def make_cb(topic):
        def cb(msg: Image) -> None:
            now = time.monotonic()
            if now - last.get(topic, 0.0) >= PRINT_PERIOD_S:
                last[topic] = now
                mean = np.frombuffer(bytes(msg.data), np.uint8).mean()
                print(f'{topic:24s} mean brightness {mean:6.1f}', flush=True)
        return cb

    subs = [node.create_subscription(Image, t, make_cb(t),
                                     qos_profile_sensor_data)
            for t in args.topics]
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Ctrl-C can interrupt a take while the context shuts down.
        if rclpy.ok():
            raise
    finally:
        del subs
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
