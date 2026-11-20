#!/usr/bin/env python3
"""
Replay perception's contract sample timeline to mission_nav.

Reads perception's `samples/contract/scenario.yaml` (read only; owned by
perception) and publishes each step on its contract topic with the contract
QoS (docs/SPEC.md 7.1), so mission_nav can be exercised without the perception
stack (simulation or robot):

- header.stamp "now" becomes the send time (minus --stamp-age-s, to test
  the curtain freshness rule);
- AttentionRequest.expires becomes send time + expires_in_s;
- hints with repeat_hz are republished for repeat_for_s, as perception does
  while a feature is in view.

Usage:
  python3 play_contract.py [--samples DIR] [--speed 1.0] [--start-at 0]
                           [--step] [--stamp-age-s 0] [--only TOPIC ...]

--step waits for Enter before each step instead of following the clock
(the timeline's robot positions are illustrative). Run with the same
ROS_DOMAIN_ID as mission_nav.
"""

import argparse
import os
import sys
import threading
import time
from typing import Any, Dict, List

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message
import yaml

DEFAULT_SAMPLES = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'perception',
    'lite3_perception', 'samples', 'contract')


def _qos(spec: Dict[str, Any]) -> QoSProfile:
    return QoSProfile(
        depth=int(spec.get('depth', 10)),
        reliability=(ReliabilityPolicy.RELIABLE
                     if spec.get('reliability') == 'reliable'
                     else ReliabilityPolicy.BEST_EFFORT),
        durability=(DurabilityPolicy.TRANSIENT_LOCAL
                    if spec.get('durability') == 'transient_local'
                    else DurabilityPolicy.VOLATILE))


def _stamp(seconds: float) -> Dict[str, int]:
    sec = int(seconds)
    return {'sec': sec, 'nanosec': int((seconds - sec) * 1e9)}


class Player(Node):
    """Publishes the timeline steps."""

    def __init__(self, samples: str, scenario: Dict[str, Any],
                 stamp_age_s: float) -> None:
        super().__init__('contract_player')
        self._samples = samples
        self._stamp_age = stamp_age_s
        self._types = {}
        self._pubs = {}
        for topic, spec in scenario['topics'].items():
            self._types[topic] = get_message(spec['type'])
            self._pubs[topic] = self.create_publisher(
                self._types[topic], topic, _qos(spec['qos']))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def build(self, step: Dict[str, Any]):
        """Return the message for a step, with stamps and expiry filled in."""
        with open(os.path.join(self._samples, step['file'])) as f:
            fields = yaml.safe_load(f) or {}
        now = self._now()
        header = fields.get('header')
        if isinstance(header, dict) and header.get('stamp') == 'now':
            header['stamp'] = _stamp(now - self._stamp_age)
        if 'expires_in_s' in step:
            fields['expires'] = _stamp(now + float(step['expires_in_s']))
        msg = self._types[step['topic']]()
        set_message_fields(msg, fields)
        return msg

    def send(self, step: Dict[str, Any]) -> None:
        """Publish one step, repeating it if the step asks for that."""
        repeat_hz = float(step.get('repeat_hz', 0.0))
        count = 1
        if repeat_hz > 0.0:
            count = max(1, int(round(float(step.get('repeat_for_s', 0.0))
                                     * repeat_hz)))
        for k in range(count):
            self._pubs[step['topic']].publish(self.build(step))
            if k + 1 < count:
                time.sleep(1.0 / repeat_hz)


def main() -> int:
    """Replay the timeline."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--samples', default=DEFAULT_SAMPLES,
                    help='perception samples/contract folder')
    ap.add_argument('--speed', type=float, default=1.0,
                    help='timeline speed factor (2 = twice as fast)')
    ap.add_argument('--start-at', type=float, default=0.0,
                    help='skip steps before this timeline time (s)')
    ap.add_argument('--step', action='store_true',
                    help='wait for Enter before each step')
    ap.add_argument('--stamp-age-s', type=float, default=0.0,
                    help='make header stamps this much older than now')
    ap.add_argument('--only', nargs='*', default=None,
                    help='only these topics (e.g. /perception/attention)')
    args = ap.parse_args()
    if args.speed <= 0.0:
        ap.error('--speed must be positive')
    path = os.path.join(args.samples, 'scenario.yaml')
    if not os.path.isfile(path):
        print(f'scenario.yaml not found in {args.samples}', file=sys.stderr)
        return 1
    with open(path) as f:
        scenario = yaml.safe_load(f)
    steps: List[Dict[str, Any]] = [
        s for s in scenario['steps'] if float(s['t']) >= args.start_at
        and (args.only is None or s['topic'] in args.only)]

    rclpy.init()
    node = Player(args.samples, scenario, args.stamp_age_s)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    time.sleep(1.0)                      # discovery before the first step
    t0 = time.monotonic()
    try:
        for s in steps:
            if args.step:
                input(f"[t={s['t']}] {s['topic']} {s['file']}  (Enter) ")
            else:
                due = t0 + (float(s['t']) - args.start_at) / args.speed
                time.sleep(max(0.0, due - time.monotonic()))
            node.send(s)
            print(f"t={s['t']:>5}  {s['topic']:<24} {s['file']}"
                  f"  robot meant at {s.get('robot')}", flush=True)
        time.sleep(1.0)                  # let reliable messages go out
    except KeyboardInterrupt:
        pass
    executor.shutdown()
    spinner.join(timeout=2.0)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
