#!/usr/bin/env python3
"""
P1 gate G3 helper: compute budget and live robot checks on the NUC.

Run from the workspace root on the robot computer, with the robot powered
and standing still. Nothing here commands motion: the mission_nav launch in
P1 has no robot output, and this script only reads topics.

    source install/setup.bash
    python3 src/mission_nav/tools/g3_compute.py [--floor-bag] [--no-perception]

Steps:
  1. Live robot checks before launching anything: topic rates of the robot's
     sensors, publishers on /tf, whether anything already publishes
     odom -> base_link, installed slam_toolbox version.
  2. Optional (--floor-bag): 30 s bag of lidar, IMU and leg odometry for the
     floor-height check. Keep the robot standing on open floor, nobody within
     2 m.
  3. Launch mission_nav (and perception, if lite3_perception is installed),
     warm up, then take four snapshots of per-process RSS and CPU and of
     free -m, 30 s apart.
  4. Stop everything and write summary.txt in the output folder.
"""

import argparse
import datetime
import os
import re
import signal
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

RATE_TOPICS = ['/livox/points', '/livox/imu', '/imu/data', '/leg_odom2']
FLOOR_BAG_TOPICS = ['/livox/points', '/livox/imu', '/imu/data', '/leg_odom2',
                    '/tf_static']
GROUPS = {
    'mission_nav': re.compile(
        r'lite3_mission/|lite3_locomotion/|lite3_tof/|slam_toolbox|'
        r'pointcloud_to_laserscan|twist_mux'),
    'perception': re.compile(r'lite3_perception'),
    'ros2 launch': re.compile(r'ros2 launch'),
}
MISSION_NAV_TARGET_MB = 1500.0
TOTAL_USED_TARGET_MB = 5000.0
CPU_SAMPLE_S = 5.0
SHUTDOWN_WAIT_S = 15.0


def sh(cmd: List[str], timeout: float) -> str:
    """Run a command and return stdout+stderr; never raise."""
    try:
        res = subprocess.run(cmd, capture_output=True, text=True,
                             timeout=timeout)
        return res.stdout + res.stderr
    except subprocess.TimeoutExpired as exc:
        out = exc.stdout or b''
        return out.decode() if isinstance(out, bytes) else out
    except OSError as exc:
        return f'error: {exc}'


def topic_rates(seconds: float) -> Dict[str, str]:
    """Measure each topic's average rate in parallel."""
    procs = {t: subprocess.Popen(
        ['ros2', 'topic', 'hz', '--window', '200', t],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        start_new_session=True) for t in RATE_TOPICS}
    time.sleep(seconds)
    rates = {}
    for topic, proc in procs.items():
        os.killpg(proc.pid, signal.SIGINT)
        try:
            out, _ = proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            out, _ = proc.communicate()
        found = re.findall(r'average rate: ([0-9.]+)', out)
        rates[topic] = f'{float(found[-1]):.1f} Hz' if found else 'no data'
    return rates


def proc_table() -> List[Tuple[int, int, str]]:
    """Return (pid, rss_kb, args) for every process."""
    out = sh(['ps', '-eo', 'pid=,rss=,args='], timeout=10)
    rows = []
    for line in out.splitlines():
        parts = line.strip().split(None, 2)
        if len(parts) == 3 and parts[0].isdigit():
            rows.append((int(parts[0]), int(parts[1]), parts[2]))
    return rows


def cpu_ticks(pid: int) -> Optional[int]:
    """Return utime + stime of a process in clock ticks."""
    try:
        with open(f'/proc/{pid}/stat') as f:
            fields = f.read().rsplit(')', 1)[1].split()
        return int(fields[11]) + int(fields[12])
    except (OSError, IndexError, ValueError):
        return None


def snapshot() -> Tuple[Dict[str, Tuple[float, float]], str, List[str]]:
    """Per-group RSS (MB) and CPU (% of one core), free -m, detail lines."""
    rows = [r for r in proc_table()
            if any(g.search(r[2]) for g in GROUPS.values())]
    before = {pid: cpu_ticks(pid) for pid, _, _ in rows}
    time.sleep(CPU_SAMPLE_S)
    hz = os.sysconf('SC_CLK_TCK')
    totals: Dict[str, Tuple[float, float]] = {}
    detail = []
    for pid, rss_kb, args in rows:
        t0, t1 = before.get(pid), cpu_ticks(pid)
        cpu = 100.0 * (t1 - t0) / hz / CPU_SAMPLE_S \
            if t0 is not None and t1 is not None else 0.0
        group = next(n for n, g in GROUPS.items() if g.search(args))
        rss, c = totals.get(group, (0.0, 0.0))
        totals[group] = (rss + rss_kb / 1024.0, c + cpu)
        detail.append(f'    {rss_kb / 1024.0:7.1f} MB {cpu:6.1f} %  '
                      f'[{group}] {args[:110]}')
    return totals, sh(['free', '-m'], timeout=5), detail


def used_mb(free_out: str) -> Optional[float]:
    """Parse the 'used' column of the Mem line of free -m."""
    for line in free_out.splitlines():
        if line.startswith('Mem:'):
            return float(line.split()[2])
    return None


def start(cmd: List[str], log_path: str) -> subprocess.Popen:
    """Start a command in its own process group, logging to a file."""
    log = open(log_path, 'w')
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)


def stop(procs: List[subprocess.Popen]) -> None:
    """SIGINT each process group, then escalate if needed."""
    for sig, wait in ((signal.SIGINT, SHUTDOWN_WAIT_S),
                      (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        alive = [p for p in procs if p.poll() is None]
        if not alive:
            return
        for p in alive:
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                pass
        end = time.monotonic() + wait
        while time.monotonic() < end and any(p.poll() is None for p in alive):
            time.sleep(0.2)


def main() -> int:
    """Run the G3 procedure."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--out', default=None, help='output folder')
    ap.add_argument('--lidar-height-m', type=float, default=None,
                    help='tape-measured lidar centre height above the floor')
    ap.add_argument('--walked', choices=['yes', 'no'], default=None,
                    help='robot walked with the vendor remote during snapshots')
    ap.add_argument('--no-perception', action='store_true')
    ap.add_argument('--floor-bag', action='store_true',
                    help='record a 30 s open-floor bag first')
    ap.add_argument('--warmup', type=float, default=120.0)
    ap.add_argument('--snapshots', type=int, default=4)
    ap.add_argument('--interval', type=float, default=30.0)
    ap.add_argument('--rate-window', type=float, default=10.0)
    ap.add_argument('--bag-replay', action='store_true',
                    help='dev machine only: launch the use_sim_time variant '
                         'while a bag plays with --clock')
    args = ap.parse_args()

    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = args.out or os.path.expanduser(f'~/g3_{stamp}')
    os.makedirs(out, exist_ok=True)
    lines: List[str] = []

    def note(text: str = '') -> None:
        print(text, flush=True)
        lines.append(text)

    note(f'G3 run {stamp} on {os.uname().nodename}; output in {out}')
    commit_file = os.path.join(os.getcwd(), 'SESSION_COMMIT')
    if os.path.isfile(commit_file):
        with open(commit_file) as f:
            note(f'Code commit: {f.read().strip()}')
    note('Lidar height (tape): ' + (f'{args.lidar_height_m:.3f} m'
         if args.lidar_height_m is not None else 'not given'))
    note(f'Walked with the remote during snapshots: {args.walked or "not given"}')
    note(f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "(unset)")}, '
         f'cores={os.cpu_count()}')
    note(sh(['free', '-m'], timeout=5).rstrip())
    ver = sh(['dpkg-query', '-W', '-f', '${Version}',
              'ros-humble-slam-toolbox'], timeout=10)
    note(f'slam_toolbox package version: {ver.strip() or "not found"}')

    note('\n[1] Live robot checks (before launching mission_nav)')
    for topic, rate in topic_rates(args.rate_window).items():
        note(f'  {topic}: {rate}')
    info = sh(['ros2', 'topic', 'info', '-v', '--no-daemon', '/tf'], 20)
    pubs = info.split('Subscription count')[0]
    names = re.findall(r'Node name: (\S+)', pubs)
    if 'Unknown topic' in info or not names:
        note('  /tf publishers: none')
    else:
        note(f'  /tf publishers: {", ".join(names)}')
    echo = sh(['timeout', '4', 'ros2', 'run', 'tf2_ros', 'tf2_echo',
               'odom', 'base_link'], timeout=8)
    has_tf = 'Translation' in echo
    note('  odom -> base_link already published by the robot: '
         f'{"YES (conflicts with odom_bridge)" if has_tf else "no"}')

    if args.floor_bag:
        note('\n[2] Floor bag: keep the robot standing still on open floor')
        bag_dir = os.path.join(out, 'floor_bag')
        rec = start(['ros2', 'bag', 'record', '-o', bag_dir,
                     *FLOOR_BAG_TOPICS], os.path.join(out, 'floor_bag.log'))
        time.sleep(30.0)
        stop([rec])
        note(f'  recorded {bag_dir}')

    note('\n[3] Launching')
    launch_file = 'mission_nav_bag.launch.py' if args.bag_replay \
        else 'mission_nav.launch.py'
    procs = [start(['ros2', 'launch', 'lite3_mission', launch_file],
                   os.path.join(out, 'mission_nav.log'))]
    have_perception = 'lite3_perception' in sh(
        ['ros2', 'pkg', 'list'], timeout=20).split()
    if args.no_perception or not have_perception:
        why = 'disabled' if args.no_perception else 'lite3_perception not installed'
        note(f'  perception: not started ({why})')
    else:
        procs.append(start(['ros2', 'launch', 'lite3_perception',
                            'perception.launch.py'],
                           os.path.join(out, 'perception.log')))
        note('  perception: started')
    peak: Dict[str, float] = {}
    peak_used = 0.0
    try:
        note(f'  warm-up {args.warmup:.0f} s')
        time.sleep(args.warmup)
        for i in range(args.snapshots):
            if i:
                time.sleep(max(0.0, args.interval - CPU_SAMPLE_S))
            totals, free_out, detail = snapshot()
            note(f'\n  Snapshot {i + 1}/{args.snapshots} '
                 f'({datetime.datetime.now():%H:%M:%S})')
            for group, (rss, cpu) in sorted(totals.items()):
                note(f'    {group:12s} RSS {rss:7.1f} MB  CPU {cpu:6.1f} % of one core')
                peak[group] = max(peak.get(group, 0.0), rss)
            lines.extend(detail)
            note('    ' + free_out.strip().replace('\n', '\n    '))
            peak_used = max(peak_used, used_mb(free_out) or 0.0)
            if any(p.poll() is not None for p in procs):
                note('  WARNING: a launch exited early; see its log')
    finally:
        stop(procs)

    mn = peak.get('mission_nav', 0.0)
    note('\nSummary')
    note(f'  mission_nav peak RSS {mn:.0f} MB (target < {MISSION_NAV_TARGET_MB:.0f}): '
         f'{"OK" if mn < MISSION_NAV_TARGET_MB else "OVER"}')
    note(f'  peak used RAM {peak_used:.0f} MB (target < {TOTAL_USED_TARGET_MB:.0f}): '
         f'{"OK" if peak_used < TOTAL_USED_TARGET_MB else "OVER"}')
    with open(os.path.join(out, 'summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'\nWrote {os.path.join(out, "summary.txt")}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
