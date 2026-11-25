#!/usr/bin/env python3
"""
Live age and rate of odom -> base_footprint and map -> odom (morning test H1).

Run on the robot, next to our stack, workspace sourced, ROS_DOMAIN_ID 9:

    python3 src/mission_nav/tools/tf_age.py            # until Ctrl-C
    python3 src/mission_nav/tools/tf_age.py --for 60   # 60 s, then a summary

Each second: for each transform, the age of the newest one received (now
minus its stamp, what Nav2's lookups see) and how many arrived in that
second. At the end, median, p95 and max age over the run. Reads /tf with the
same QoS as tf2's listener (reliable, depth 100); publishes nothing.
odom -> base_footprint comes from odom_bridge (about 16 Hz on the robot,
age near 0); map -> odom from slam_toolbox (lower rate, older stamps are
normal there: transform_publish_period and its own latency).
"""

import argparse
import statistics
import time
from typing import Dict, List, Optional, Tuple

PAIRS: Tuple[Tuple[str, str], ...] = (('odom', 'base_footprint'),
                                      ('map', 'odom'))


class AgeTracker:
    """Newest stamp, per-second count and age samples for one transform."""

    def __init__(self) -> None:
        self.newest: Optional[float] = None
        self.count = 0
        self.ages: List[float] = []

    def on_stamp(self, stamp_s: float) -> None:
        """Record a received transform stamp."""
        self.count += 1
        if self.newest is None or stamp_s > self.newest:
            self.newest = stamp_s

    def sample(self, now_s: float) -> Tuple[Optional[float], int]:
        """Age of the newest stamp now and the count since the last call."""
        age = None if self.newest is None else now_s - self.newest
        if age is not None:
            self.ages.append(age)
        n, self.count = self.count, 0
        return age, n

    def summary(self) -> str:
        """Median, p95 and max of the sampled ages."""
        if not self.ages:
            return 'never received'
        a = sorted(self.ages)
        return (f'age median {statistics.median(a):.3f} s, '
                f'p95 {a[int(0.95 * (len(a) - 1))]:.3f} s, max {a[-1]:.3f} s '
                f'({len(a)} samples)')


def main() -> None:
    """Subscribe to /tf and print ages each second."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--for', dest='duration', type=float, default=0.0,
                    help='seconds to run (0: until Ctrl-C)')
    args = ap.parse_args()

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node('tf_age')
    trackers: Dict[Tuple[str, str], AgeTracker] = {
        p: AgeTracker() for p in PAIRS}

    def on_tf(msg: TFMessage) -> None:
        for t in msg.transforms:
            key = (t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'))
            if key in trackers:
                trackers[key].on_stamp(
                    t.header.stamp.sec + t.header.stamp.nanosec * 1e-9)

    def tick() -> None:
        now = node.get_clock().now().nanoseconds * 1e-9
        parts = []
        for (parent, child), tr in trackers.items():
            age, n = tr.sample(now)
            shown = '   never' if age is None else f'{age:7.3f}s'
            parts.append(f'{parent}->{child}: age {shown} {n:3d}/s')
        print(time.strftime('%H:%M:%S ') + ' | '.join(parts), flush=True)

    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(TFMessage, '/tf', on_tf, qos)
    node.create_timer(1.0, tick)
    start = time.monotonic()
    try:
        while not args.duration or time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    for (parent, child), tr in trackers.items():
        print(f'{parent} -> {child}: {tr.summary()}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
