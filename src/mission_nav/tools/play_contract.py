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
                           [--step | --follow-robot [--cell-timeout-s 60]]
                           [--stamp-age-s 0] [--only TOPIC ...]
  python3 play_contract.py --send FILE [FILE ...] [--expires-in-s 45]
                           [--stamp-age-s 0]

--step waits for Enter before each step instead of following the clock.
--follow-robot (closed-loop simulation, `sim_run.sh` with CONTRACT=1, on
the `arena_contract` arena that matches the samples' mock layout) holds each
step until the robot is in the step's `robot` cell (TF arena ->
base_footprint), or until --cell-timeout-s has passed; consecutive steps in
the same cell are one visit and wait only for their timeline spacing. --send publishes the given files once (e.g. the
variants), on the topic the scenario lists for them. Run with the same
ROS_DOMAIN_ID as mission_nav.
"""

import argparse
import math
import os
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from ament_index_python.packages import (get_package_share_directory,
                                         PackageNotFoundError)
import rclpy
from rclpy.executors import (ExternalShutdownException,
                             SingleThreadedExecutor)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.set_message import set_message_fields
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

DEFAULT_SAMPLES = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'perception',
    'lite3_perception', 'samples', 'contract')


def _cell_pitch() -> float:
    """Cell pitch from the shared lite3_bringup arena.yaml (1.02 m)."""
    try:
        path = os.path.join(get_package_share_directory('lite3_bringup'),
                            'config', 'arena.yaml')
        with open(path) as f:
            return float(yaml.safe_load(f)['cell_pitch_m'])
    except (PackageNotFoundError, OSError, KeyError, TypeError):
        return 1.02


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
        self._pitch = _cell_pitch()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        for topic, spec in scenario['topics'].items():
            self._types[topic] = get_message(spec['type'])
            self._pubs[topic] = self.create_publisher(
                self._types[topic], topic, _qos(spec['qos']))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def robot_cell(self) -> Optional[Tuple[int, int]]:
        """Return the robot's arena cell from TF, or None if unknown."""
        try:
            t = self._tf_buffer.lookup_transform('arena', 'base_footprint',
                                                 Time())
        except TransformException:
            return None
        x, y = t.transform.translation.x, t.transform.translation.y
        return (int(math.floor(x / self._pitch + 0.5)),
                int(math.floor(y / self._pitch + 0.5)))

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


def _wait_for_step(node: Player, s: Dict[str, Any], earliest: float,
                   same_visit: bool, args: argparse.Namespace) -> str:
    """Block until a step is due; return a note on how it was released."""
    time.sleep(max(0.0, earliest - time.monotonic()))
    if not args.follow_robot or s.get('robot') is None:
        return ''
    if same_visit:
        return 'same visit'
    want = tuple(int(v) for v in s['robot'])
    deadline = time.monotonic() + args.cell_timeout_s
    while time.monotonic() < deadline:
        if node.robot_cell() == want:
            return f'robot in {want}'
        time.sleep(0.1)
    return f'robot not in {want} after {args.cell_timeout_s:.0f} s ' \
        f'(at {node.robot_cell()}); sent anyway'


def _topic_of(scenario: Dict[str, Any], file: str) -> Optional[str]:
    for s in scenario.get('steps', []) + scenario.get('variants', []):
        if s['file'] == file:
            return s['topic']
    return None


def main() -> int:
    """Replay the timeline, or send single files."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--samples', default=DEFAULT_SAMPLES,
                    help='perception samples/contract folder')
    ap.add_argument('--speed', type=float, default=1.0,
                    help='timeline speed factor (2 = twice as fast)')
    ap.add_argument('--start-at', type=float, default=0.0,
                    help='skip steps before this timeline time (s)')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--step', action='store_true',
                      help='wait for Enter before each step')
    mode.add_argument('--follow-robot', action='store_true',
                      help="hold each step until the robot is in its cell")
    mode.add_argument('--send', nargs='+', metavar='FILE',
                      help='send these files once (relative to --samples)')
    ap.add_argument('--cell-timeout-s', type=float, default=60.0,
                    help='--follow-robot: send anyway after this wait')
    ap.add_argument('--expires-in-s', type=float, default=45.0,
                    help='--send: attention expiry after send time')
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
    if args.send:
        steps: List[Dict[str, Any]] = []
        for file in args.send:
            topic = _topic_of(scenario, file)
            if topic is None:
                print(f'{file} is not listed in scenario.yaml',
                      file=sys.stderr)
                return 1
            step = {'t': 0, 'topic': topic, 'file': file}
            if topic == '/perception/attention':
                step['expires_in_s'] = args.expires_in_s
            steps.append(step)
    else:
        steps = [
            s for s in scenario['steps'] if float(s['t']) >= args.start_at
            and (args.only is None or s['topic'] in args.only)]

    rclpy.init()
    node = Player(args.samples, scenario, args.stamp_age_s)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin() -> None:
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()
    time.sleep(1.0)                      # discovery (and TF) before step 1
    t0 = time.monotonic()
    prev: Optional[Tuple[float, float]] = None    # (timeline t, sent at)
    prev_robot = None
    try:
        for s in steps:
            note = ''
            if args.step:
                input(f"[t={s['t']}] {s['topic']} {s['file']}  (Enter) ")
            elif args.follow_robot:
                earliest = t0 if prev is None else \
                    prev[1] + (float(s['t']) - prev[0]) / args.speed
                note = _wait_for_step(node, s, earliest,
                                      s.get('robot') == prev_robot, args)
            elif not args.send:
                due = t0 + (float(s['t']) - args.start_at) / args.speed
                time.sleep(max(0.0, due - time.monotonic()))
            prev = (float(s['t']), time.monotonic())
            prev_robot = s.get('robot')
            node.send(s)
            print(f"t={s['t']:>5}  {s['topic']:<24} {s['file']}"
                  f"  robot meant at {s.get('robot')}"
                  + (f'  [{note}]' if note else ''), flush=True)
        time.sleep(1.0)                  # let reliable messages go out
    except (KeyboardInterrupt, RuntimeError):
        pass                             # RCLError after Ctrl-C shutdown
    executor.shutdown()
    spinner.join(timeout=2.0)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
