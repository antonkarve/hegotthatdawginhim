#!/usr/bin/env python3
"""
Summarise a robot-session bag for the P1/P2 HUMAN tests (plan P2, appendix).

  python3 tools/session_report.py BAG [BAG ...]

Per bag:
- which topics were recorded, and at what rates;
- gyro: yaw integrated from /imu/data, and the yaw at each still hold (P2-H4
  compares one with the angle measured on the floor);
- each entry into STATE_LAUNCH_ALIGN: time to ALIGNED or FAILED, last
  error_px, nudges, the largest command, any command other than angular.z,
  and how fast launch_seq went quiet after the state was left (P2-H1..H3);
- robot response: the share of commanded time the gyro shows turning, and
  the delay from command to turn. These check the simulation's assumptions
  (pulse_w followed, about 0.15 s delay).
"""

import math
from typing import Dict, List, Optional, Tuple

LAUNCH_ALIGN = 9
NAMES = {0: 'IDLE', 1: 'SEARCHING', 2: 'ALIGNING', 3: 'ALIGNED', 4: 'FAILED'}
TOPICS = ('/camera/color/image_raw/compressed', '/camera/color/image_raw',
          '/imu/data', '/mission/state', '/launch_seq/status',
          '/launch_seq/cmd_vel', '/cmd_vel/launch', '/cmd_vel',
          '/launch_seq/debug/image/compressed')


def integrate_yaw(imu: List[Tuple[float, float]], max_dt: float = 0.2
                  ) -> List[Tuple[float, float]]:
    """(t, yaw_deg) from (t, wz rad/s) by the trapezoid rule; gaps skipped."""
    out = []
    yaw = 0.0
    for i, (t, w) in enumerate(imu):
        if i:
            t0, w0 = imu[i - 1]
            if 0.0 < t - t0 <= max_dt:
                yaw += 0.5 * (w + w0) * (t - t0)
        out.append((t, math.degrees(yaw)))
    return out


def holds(imu: List[Tuple[float, float]], yaw: List[Tuple[float, float]],
          still: float = 0.03, min_s: float = 1.0) -> List[Tuple[float, float]]:
    """(start time, mean yaw deg) of each stretch with |wz| below still."""
    out = []
    start = None
    acc: List[float] = []
    for (t, w), (_, y) in zip(imu, yaw):
        if abs(w) < still:
            if start is None:
                start, acc = t, []
            acc.append(y)
        else:
            if start is not None and t - start >= min_s:
                out.append((start, sum(acc) / len(acc)))
            start = None
    if start is not None and imu and imu[-1][0] - start >= min_s:
        out.append((start, sum(acc) / len(acc)))
    return out


def response(cmds: List[Tuple[float, float]], imu: List[Tuple[float, float]],
             moving: float = 0.05) -> Tuple[Optional[float], Optional[float]]:
    """
    Share of commanded time the robot turned, and the median delay.

    A command is nonzero angular.z; the robot turns when |wz| >= moving in
    the commanded direction within 1 s. Delay: from the start of each
    command burst to the first such gyro sample.
    """
    commanded = [(t, w) for t, w in cmds if abs(w) > 1e-6]
    if not commanded or not imu:
        return None, None
    followed = 0
    delays = []
    burst_start = None
    prev_t = None
    j = 0
    for t, w in commanded:
        if prev_t is None or t - prev_t > 0.3:
            burst_start = t
            k = j
            while k < len(imu) and imu[k][0] < t:
                k += 1
            while k < len(imu) and imu[k][0] <= t + 1.0:
                if imu[k][1] * w > 0 and abs(imu[k][1]) >= moving:
                    delays.append(imu[k][0] - burst_start)
                    break
                k += 1
        prev_t = t
        while j < len(imu) and imu[j][0] < t:
            j += 1
        window = [g for tt, g in imu[j:j + 50] if tt <= t + 0.5]
        if any(g * w > 0 and abs(g) >= moving for g in window):
            followed += 1
    delays.sort()
    median = delays[len(delays) // 2] if delays else None
    return followed / len(commanded), median


def attempts(states: List[Tuple[float, int]],
             status: List[Tuple[float, object]],
             cmds: List[Tuple[float, object]]) -> List[Dict]:
    """One summary per entry into LAUNCH_ALIGN."""
    out = []
    entries = []
    prev = None
    for t, s in states:
        if s == LAUNCH_ALIGN and prev != LAUNCH_ALIGN:
            entries.append([t, None])
        elif s != LAUNCH_ALIGN and prev == LAUNCH_ALIGN and entries:
            entries[-1][1] = t
        prev = s
    for t_in, t_out in entries:
        end = t_out if t_out is not None else math.inf
        st = [(t, m) for t, m in status if t_in <= t <= end]
        result = next(((t, m) for t, m in st if m.status in (3, 4)), None)
        nudges = 0
        last_reason = ''
        for _, m in st:
            if m.reason == 'nudging' and last_reason != 'nudging':
                nudges += 1
            last_reason = m.reason
        cm = [(t, m) for t, m in cmds if t_in <= t <= end]
        other = [t for t, m in cm if any(
            abs(v) > 1e-9 for v in (m.linear.x, m.linear.y, m.linear.z,
                                    m.angular.x, m.angular.y))]
        quiet = None
        if t_out is not None:
            after = [t for t, m in cmds if t > t_out]
            quiet = (after[-1] - t_out) if after else 0.0
        out.append({
            'entered_s': t_in,
            'result': None if result is None else NAMES[result[1].status],
            'time_to_result_s': None if result is None
            else result[0] - t_in,
            'error_px': None if result is None else result[1].error_px,
            'reason': None if result is None else result[1].reason,
            'nudges': nudges,
            'max_cmd': max((abs(m.angular.z) for _, m in cm), default=0.0),
            'non_yaw_commands': len(other),
            'launch_seq_cmds_after_leaving_s': quiet,
        })
    return out


def read_bag(path: str) -> Dict[str, List[Tuple[float, object]]]:
    """Messages of the topics of interest, as (time s, message)."""
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in TOPICS if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    out: Dict[str, List[Tuple[float, object]]] = {t: [] for t in wanted}
    images = ('/camera/color/image_raw', '/camera/color/image_raw/compressed',
              '/launch_seq/debug/image/compressed')
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        # Images are only counted, not decoded.
        msg = None if topic in images else deserialize_message(
            data, classes[topic])
        out[topic].append((t_ns * 1e-9, msg))
    return out


def report(path: str) -> None:
    """Print the summary of one bag."""
    msgs = read_bag(path)
    print(f'== {path}')
    for topic in TOPICS:
        rows = msgs.get(topic)
        if rows is None:
            print(f'  {topic}: not recorded')
            continue
        span = rows[-1][0] - rows[0][0] if len(rows) > 1 else 0.0
        rate = (len(rows) - 1) / span if span > 0 else 0.0
        print(f'  {topic}: {len(rows)} msgs, {rate:.1f} Hz')
    imu = [(t, m.angular_velocity.z) for t, m in msgs.get('/imu/data', [])]
    if imu:
        yaw = integrate_yaw(imu)
        ys = [y for _, y in yaw]
        print(f'  gyro yaw: min {min(ys):+.1f} deg, max {max(ys):+.1f} deg, '
              f'end {ys[-1]:+.1f} deg (left positive)')
        t0 = imu[0][0]
        for t, y in holds(imu, yaw):
            print(f'    still from {t - t0:6.1f} s at {y:+6.1f} deg')
    states = [(t, m.state) for t, m in msgs.get('/mission/state', [])]
    status = msgs.get('/launch_seq/status', [])
    cmds = msgs.get('/launch_seq/cmd_vel', [])
    for a in attempts(states, status, cmds):
        print('  attempt: ' + ', '.join(
            f'{k} {v:.2f}' if isinstance(v, float) else f'{k} {v}'
            for k, v in a.items()))
    robot = msgs.get('/cmd_vel/launch') or cmds
    if robot and imu:
        share, delay = response([(t, m.angular.z) for t, m in robot], imu)
        print(f'  robot turned in {100 * share:.0f} % of commanded samples; '
              f'median delay {"n/a" if delay is None else f"{delay:.2f} s"}')


def main() -> int:
    """Report every bag given."""
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('bags', nargs='+')
    for path in ap.parse_args().bags:
        report(path)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
