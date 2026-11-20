#!/usr/bin/env python3
"""
Republish topics at a lower rate under a prefix, for recording bags.

Messages pass through serialized and unchanged; only the header stamp is
read, and frames are gated on it with the detector's RateGate, so the
recorded rate does not depend on CPU load or arrival jitter. For recording
only (PLAN_P2_PERCEPTION.md, session B): the side images go into the bag at
10 Hz as /bag/cam_<side>/image_raw/compressed and are remapped back on
replay. Every topic must have a leading std_msgs/Header.

Usage (workspace sourced):
  python3 tools/bag_throttle.py /cam_left/image_raw/compressed \
      /cam_right/image_raw/compressed --rate 10
"""

import argparse
import time
from typing import Dict, List

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from lite3_perception.core.detection import RateGate
from lite3_perception.core.rate_stats import stamp_from_cdr

DISCOVERY_TIMEOUT_S = 15.0
SUB_DEPTH = 5
PUB_DEPTH = 10


def output_topic(prefix: str, topic: str) -> str:
    """Return the throttled topic name: prefix + topic, one slash between."""
    return '/' + '/'.join(p for p in (prefix + '/' + topic).split('/') if p)


class Throttle(Node):
    """Gates each topic on header stamps and republishes the bytes."""

    def __init__(self, topics: List[str], rate_hz: float, prefix: str,
                 stats_period_s: float) -> None:
        super().__init__('bag_throttle')
        self._rate = rate_hz
        self._prefix = prefix
        self._pending = list(topics)
        self._gates: Dict[str, RateGate] = {}
        self._pubs = {}
        self._subs = []
        self.received: Dict[str, int] = {t: 0 for t in topics}
        self.sent: Dict[str, int] = {t: 0 for t in topics}
        self.unreadable: Dict[str, int] = {t: 0 for t in topics}
        # Best effort accepts both reliable and best-effort publishers.
        self._sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=SUB_DEPTH,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=PUB_DEPTH,
            reliability=ReliabilityPolicy.RELIABLE)
        if stats_period_s > 0:
            self.create_timer(stats_period_s, self.log_stats)

    def try_subscribe(self) -> List[str]:
        """Subscribe to every topic whose type is known; return the rest."""
        types = dict(self.get_topic_names_and_types())
        still = []
        for topic in self._pending:
            if topic not in types:
                still.append(topic)
                continue
            msg_type = get_message(types[topic][0])
            fields = list(msg_type.get_fields_and_field_types().items())
            if not fields or fields[0] != ('header', 'std_msgs/Header'):
                raise SystemExit(f'{topic}: {types[topic][0]} has no leading '
                                 'header, so it cannot be gated on stamps')
            out = output_topic(self._prefix, topic)
            self._gates[topic] = RateGate(self._rate)
            self._pubs[topic] = self.create_publisher(
                msg_type, out, self._pub_qos)
            self._subs.append(self.create_subscription(
                msg_type, topic, self._callback(topic), self._sub_qos,
                raw=True))
            self.get_logger().info(
                f'{topic} -> {out} at {self._rate:g} Hz ({types[topic][0]})')
        self._pending = still
        return still

    def _callback(self, topic: str):
        def cb(data: bytes) -> None:
            self.received[topic] += 1
            try:
                sec, nsec = stamp_from_cdr(data)
            except ValueError:
                self.unreadable[topic] += 1
                return
            if self._gates[topic].offer(sec + nsec * 1e-9):
                self._pubs[topic].publish(data)
                self.sent[topic] += 1
        return cb

    def stats_line(self) -> str:
        """Return message counts per topic since the start."""
        parts = []
        for topic in self.received:
            part = f'{topic} in {self.received[topic]} out {self.sent[topic]}'
            if self.unreadable[topic]:
                part += f' unreadable {self.unreadable[topic]}'
            parts.append(part)
        return 'stats: ' + '; '.join(parts)

    def log_stats(self) -> None:
        """Log the stats line."""
        self.get_logger().info(self.stats_line())


def main() -> None:
    """Run the throttle until Ctrl-C."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('topics', nargs='+')
    parser.add_argument('--rate', type=float, required=True,
                        help='output rate per topic in Hz')
    parser.add_argument('--prefix', default='/bag',
                        help='namespace for the output topics')
    parser.add_argument('--stats-period', type=float, default=30.0,
                        help='seconds between stats lines (0: none)')
    args, ros_args = parser.parse_known_args()
    if args.rate <= 0:
        parser.error('--rate must be positive')

    rclpy.init(args=ros_args)
    node = Throttle(args.topics, args.rate, args.prefix, args.stats_period)
    try:
        deadline = time.monotonic() + DISCOVERY_TIMEOUT_S
        while node.try_subscribe() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        missing = node.try_subscribe()
        if missing:
            node.get_logger().error('not found: ' + ', '.join(missing))
            raise SystemExit(1)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Ctrl-C can interrupt a take while the context shuts down.
        if rclpy.ok():
            raise
    finally:
        # The context may already be shut down (SIGTERM), so print.
        print(node.stats_line(), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
