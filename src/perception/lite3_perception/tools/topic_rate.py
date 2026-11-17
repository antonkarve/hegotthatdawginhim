#!/usr/bin/env python3
"""
Measure topic rates from header stamps and receive times.

Replaces `ros2 topic hz`, which under-reads large images. Messages are
received serialized; only the header stamp is read, so image size does not
slow the measurement.

Usage (workspace sourced):
  python3 tools/topic_rate.py /cam_left/image_raw /cam_right/image_raw \
      --duration 60
"""

import argparse
import time
from typing import Dict, List

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy)
from rosidl_runtime_py.utilities import get_message

from lite3_perception.core.rate_stats import rate_stats, stamp_from_cdr

DISCOVERY_TIMEOUT_S = 10.0
QOS_DEPTH = 50


def _has_leading_header(msg_type) -> bool:
    fields = list(msg_type.get_fields_and_field_types().items())
    return bool(fields) and fields[0] == ('header', 'std_msgs/Header')


class RateProbe(Node):
    """Subscribes to topics and records stamp and receive times."""

    def __init__(self, topics: List[str], reliable: bool) -> None:
        super().__init__('topic_rate_probe')
        self.stamps: Dict[str, List[float]] = {t: [] for t in topics}
        self.received: Dict[str, List[float]] = {t: [] for t in topics}
        self.errors: Dict[str, int] = {t: 0 for t in topics}
        self.headers: Dict[str, bool] = {}
        self._qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=QOS_DEPTH,
            reliability=(ReliabilityPolicy.RELIABLE if reliable
                         else ReliabilityPolicy.BEST_EFFORT))
        self._pending = list(topics)
        self._subs = []

    def try_subscribe(self) -> List[str]:
        """Subscribe to every topic whose type is known; return the rest."""
        types = dict(self.get_topic_names_and_types())
        still = []
        for topic in self._pending:
            if topic not in types:
                still.append(topic)
                continue
            msg_type = get_message(types[topic][0])
            self.headers[topic] = _has_leading_header(msg_type)
            self._subs.append(self.create_subscription(
                msg_type, topic, self._callback(topic), self._qos,
                raw=True))
            self.get_logger().info(
                f'{topic}: {types[topic][0]}'
                + ('' if self.headers[topic] else ' (no header)'))
        self._pending = still
        return still

    def _callback(self, topic: str):
        def cb(data: bytes) -> None:
            self.received[topic].append(time.monotonic())
            if not self.headers[topic]:
                return
            try:
                sec, nsec = stamp_from_cdr(data)
                self.stamps[topic].append(sec + nsec * 1e-9)
            except ValueError:
                self.errors[topic] += 1
        return cb

    def report(self) -> None:
        """Print stats for every topic."""
        for topic in self.stamps:
            print(topic)
            for label, times in (('stamp  ', self.stamps[topic]),
                                 ('receive', self.received[topic])):
                stats = rate_stats(times)
                print(f'  {label}: '
                      + (stats.format() if stats else f'n={len(times)}'))
            if self.errors[topic]:
                print(f'  unreadable stamps: {self.errors[topic]}')


def main() -> None:
    """Run the probe."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('topics', nargs='+')
    parser.add_argument('--duration', type=float, default=30.0,
                        help='seconds to measure after subscribing')
    parser.add_argument('--reliable', action='store_true',
                        help='reliable QoS (default best effort)')
    args = parser.parse_args()

    rclpy.init()
    node = RateProbe(args.topics, args.reliable)
    try:
        deadline = time.monotonic() + DISCOVERY_TIMEOUT_S
        while node.try_subscribe() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        missing = node.try_subscribe()
        if missing:
            print('not found: ' + ', '.join(missing))
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Ctrl-C can interrupt a take while the context shuts down.
        if rclpy.ok():
            raise
    finally:
        node.report()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
