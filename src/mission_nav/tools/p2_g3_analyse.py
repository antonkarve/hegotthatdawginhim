#!/usr/bin/env python3
"""
Analyse a P2 G3 session folder written by p2_g3_session.py.

Reads events.csv and the bag, and writes results.md: leg motion onset and
stop delays from /joint_states for every logged command start and expected
stop, the commands our stack sent (/cmd_vel, /simple_cmd), every topic seen
with its rate, and the topics that were busier while the owner pressed App
and remote buttons than in the idle baseline (candidates for MANUAL
detection). Read-only; runs on the robot or on the dev machine.

    python3 src/mission_nav/tools/p2_g3_analyse.py ~/robot_session/p2_g3
"""

import argparse
import bisect
import csv
import math
import os
import sys
from collections import defaultdict
from typing import Dict, List, Optional, Tuple

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

JOINT_TOPIC = '/joint_states'
DECODE = {JOINT_TOPIC, '/cmd_vel', '/cmd_vel/mux', '/simple_cmd'}
WINDOW_S = 6.0                   # look this far after an event


def read_events(folder: str) -> List[Tuple[float, str, str, str]]:
    """Return (time, step, kind, detail) rows from events.csv."""
    with open(os.path.join(folder, 'events.csv')) as f:
        return [(float(r['wall_time']), r['step'], r['kind'], r['detail'])
                for r in csv.DictReader(f)]


def read_bag(path: str):
    """Return per-topic receive times, types and decoded messages."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    times: Dict[str, List[float]] = defaultdict(list)
    decoded: Dict[str, List[Tuple[float, object]]] = defaultdict(list)
    classes = {}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        times[topic].append(t)
        if topic in DECODE:
            if topic not in classes:
                try:
                    classes[topic] = get_message(types[topic])
                except (AttributeError, ModuleNotFoundError, ValueError):
                    classes[topic] = None
            if classes[topic] is not None:
                decoded[topic].append(
                    (t, deserialize_message(data, classes[topic])))
    return times, types, decoded


def joint_speed(msgs: List[Tuple[float, object]]) -> List[Tuple[float, float]]:
    """Max absolute joint speed per message (from velocity, else positions)."""
    out = []
    prev = None
    for t, m in msgs:
        if len(m.velocity) and all(math.isfinite(v) for v in m.velocity):
            out.append((t, max(abs(v) for v in m.velocity)))
        elif prev is not None and t > prev[0] and \
                len(m.position) == len(prev[1]):
            dt = t - prev[0]
            out.append((t, max(abs(a - b) / dt
                               for a, b in zip(m.position, prev[1]))))
        prev = (t, list(m.position))
    return out


def moving_at(speeds, times, t, threshold) -> Optional[bool]:
    """Whether the legs were moving at time t (None without data)."""
    i = bisect.bisect_right(times, t) - 1
    if i < 0 or t - times[i] > 0.5:
        return None
    return speeds[i][1] > threshold


def first_change(speeds, times, t0, want_moving, threshold, hold_s):
    """Seconds from t0 until motion state equals want_moving for hold_s."""
    i = bisect.bisect_left(times, t0)
    start = None
    while i < len(speeds) and speeds[i][0] <= t0 + WINDOW_S:
        state = speeds[i][1] > threshold
        if state == want_moving:
            start = speeds[i][0] if start is None else start
            if speeds[i][0] - start >= hold_s:
                return start - t0
        else:
            start = None
        i += 1
    return None


def main() -> int:
    """Write results.md for one session folder."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('folder')
    ap.add_argument('--moving-rad-s', type=float, default=0.3,
                    help='joint speed above which the legs count as moving')
    ap.add_argument('--hold-s', type=float, default=0.3,
                    help='time a motion state must last to count')
    args = ap.parse_args()
    folder = os.path.expanduser(args.folder)
    events = read_events(folder)
    bag = os.path.join(folder, 'bag')
    lines = [f'# P2 G3 results: {os.path.basename(folder)}', '']
    if not os.path.isdir(bag):
        lines.append('No bag found; only events are available.')
        times, types, decoded = {}, {}, {}
    else:
        times, types, decoded = read_bag(bag)

    speeds = joint_speed(decoded.get(JOINT_TOPIC, []))
    stimes = [t for t, _ in speeds]
    lines += ['## Delays from /joint_states', '',
              f'Legs count as moving above {args.moving_rad_s} rad/s for '
              f'{args.hold_s} s.' if speeds else
              f'No decodable `{JOINT_TOPIC}` in the bag: use the video.', '',
              '| Step | Event | Moving before | Delay (s) |', '|---|---|---|---|']
    for t, step, kind, detail in events:
        if kind not in ('cmd_start', 'expect_stop', 'cmd_stop'):
            continue
        want = kind == 'cmd_start'
        before = moving_at(speeds, stimes, t, args.moving_rad_s) \
            if speeds else None
        delay = first_change(speeds, stimes, t, want, args.moving_rad_s,
                             args.hold_s) if speeds else None
        what = 'to motion' if want else 'to stop'
        result = f'{delay:.2f} {what}' if delay is not None \
            else f'no change within {WINDOW_S:.0f} s'
        lines.append(f'| {step} | {detail} | {before} | {result} |')

    lines += ['', '## Commands sent', '']
    codes = decoded.get('/simple_cmd', [])
    lines.append(f'`/simple_cmd` messages: {len(codes)}')
    for t, m in codes:
        lines.append(f'- {t:.3f}: 0x{m.cmd_code & 0xFFFFFFFF:08X} '
                     f'size {m.size} type {m.type}')
    cmd = decoded.get('/cmd_vel', [])
    if cmd:
        top = max(abs(m.linear.x) for _, m in cmd)
        lines.append(f'`/cmd_vel`: {len(cmd)} messages, max |linear.x| '
                     f'{top:.3f} m/s')

    lines += ['', '## Operator answers and results', '']
    for t, step, kind, detail in events:
        if kind in ('answer', 'set_gait', 'result', 'retry', 'error',
                    'interrupted'):
            lines.append(f'- step {step} {kind}: {detail}')

    def window(start_kind, end_kind):
        s = next((t for t, _, k, _ in events if k == start_kind), None)
        e = next((t for t, _, k, _ in events if k == end_kind), None)
        return (s, e) if s is not None and e is not None else None

    base, press = window('baseline_start', 'baseline_end'), \
        window('buttons_start', 'buttons_end')
    lines += ['', '## Topics busier while pressing buttons (MANUAL candidates)',
              '']
    if base and press:
        rows = []
        for topic, ts in times.items():
            nb = sum(base[0] <= t <= base[1] for t in ts)
            np_ = sum(press[0] <= t <= press[1] for t in ts)
            if np_ > nb:
                rows.append((np_ - nb, topic, nb, np_))
        lines += ['| Topic | Type | Idle msgs | Pressing msgs |', '|---|---|---|---|']
        lines += [f'| {tp} | {types.get(tp, "")} | {nb} | {n} |'
                  for _, tp, nb, n in sorted(rows, reverse=True)]
        if not rows:
            lines.append('| (none) | | | |')
    else:
        lines.append('Button windows not found in events.csv.')

    lines += ['', '## All topics in the bag', '',
              '| Topic | Type | Messages | Mean rate (Hz) |', '|---|---|---|---|']
    for topic in sorted(times):
        ts = times[topic]
        rate = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and \
            ts[-1] > ts[0] else 0.0
        lines.append(f'| {topic} | {types.get(topic, "")} | {len(ts)} | '
                     f'{rate:.1f} |')

    path = os.path.join(folder, 'results.md')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'Written {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
