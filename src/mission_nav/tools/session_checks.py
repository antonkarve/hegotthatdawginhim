#!/usr/bin/env python3
"""
Robot-session pre-checks (ROBOT_SESSION_P1G3_P2G3.md, step 2).

Run on the Group 9 computer from the workspace root after sourcing ROS.
Read-only: lists topics and packages, sends nothing. Writes checks.txt in
the output folder and exits non-zero if a required check fails.

    python3 src/mission_nav/tools/session_checks.py --out ~/robot_session/checks
"""

import argparse
import datetime
import os
import subprocess
import sys
from typing import List, Tuple

REQUIRED_PACKAGES = ['slam_toolbox', 'pointcloud_to_laserscan', 'twist_mux']
# Needed only for the autonomous run (P3), not for P1/P2 or the data session.
NAV2_PACKAGES = ['nav2_controller', 'nav2_planner', 'nav2_behaviors',
                 'nav2_bt_navigator', 'nav2_velocity_smoother',
                 'nav2_lifecycle_manager', 'nav2_navfn_planner',
                 'nav2_regulated_pure_pursuit_controller', 'nav2_msgs',
                 'nav2_map_server']
ROBOT_TOPICS = ['/livox/points', '/livox/imu', '/imu/data', '/leg_odom2',
                '/tf_static']
# The command topics appear on domain 9 only once something here publishes
# them (the domain bridge to the System Computer subscribes lazily, seen
# 2026-11-18); p2_g3_session.py checks their robot-side subscribers.
INFO_TOPICS = ['/cmd_vel', '/simple_cmd']
# Needed only for the automatic P2 G3 delay figures; video is the fallback.
WARN_TOPICS = ['/joint_states']
EXPECTED_SIMPLE_CMD = ['int32 cmd_code', 'int32 size', 'int32 type']
MIN_FREE_GB = 2.0


def sh(cmd: List[str], timeout: float = 30.0) -> str:
    """Run a command; return stdout+stderr, never raise."""
    try:
        res = subprocess.run(cmd, capture_output=True, text=True,
                             timeout=timeout)
        return (res.stdout + res.stderr).strip()
    except (subprocess.TimeoutExpired, OSError) as exc:
        return f'ERROR: {exc}'


def session_commit(root: str) -> str:
    """Return the commit recorded in the transfer archive, if any."""
    path = os.path.join(root, 'SESSION_COMMIT')
    if os.path.isfile(path):
        with open(path) as f:
            return f.read().strip()
    return sh(['git', '-C', root, 'rev-parse', '--short', 'HEAD'])


def main() -> int:
    """Run the checks and write checks.txt."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--out', default=None)
    ap.add_argument('--root', default=os.getcwd(), help='workspace root')
    args = ap.parse_args()
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = args.out or os.path.expanduser(f'~/checks_{stamp}')
    os.makedirs(out, exist_ok=True)
    lines: List[str] = []
    results: List[Tuple[str, bool]] = []

    def note(text: str = '') -> None:
        print(text, flush=True)
        lines.append(text)

    def check(name: str, ok: bool, detail: str) -> None:
        results.append((name, ok))
        note(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')

    note(f'Session checks {stamp} on {os.uname().nodename}')
    note(f'Code commit: {session_commit(args.root)}')
    distro = os.environ.get('ROS_DISTRO', '')
    check('ROS_DISTRO is humble', distro == 'humble', distro or '(unset)')
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    check('ROS_DOMAIN_ID is 9', domain == '9', domain or '(unset)')
    local = os.environ.get('ROS_LOCALHOST_ONLY', '0')
    check('ROS_LOCALHOST_ONLY off', local in ('', '0'), local)

    topics = sh(['ros2', 'topic', 'list', '--no-daemon']).split()
    for t in ROBOT_TOPICS:
        check(f'topic {t}', t in topics, 'present' if t in topics else
              'missing')
    for t in INFO_TOPICS:
        note(f'[INFO] topic {t}: '
             f'{"present" if t in topics else "absent (normal until we publish it)"}')
    for t in WARN_TOPICS:
        note(f'[{"PASS" if t in topics else "WARN"}] topic {t}: '
             f'{"present" if t in topics else "missing: P2 G3 delays need the video"}')
    pkgs = sh(['ros2', 'pkg', 'list']).split()
    for p in REQUIRED_PACKAGES:
        check(f'package {p}', p in pkgs, 'installed' if p in pkgs else
              'missing (needs sudo apt: ask Luke first)')
    # Perception runs from the same workspace (2026-11-25): its package and
    # its pip modules (requirements.txt, installed with pip --user).
    check('package lite3_perception', 'lite3_perception' in pkgs,
          'installed' if 'lite3_perception' in pkgs else
          'missing: the workspace build did not include perception')
    mods = sh(['python3', '-c', 'import numpy, cv2, openvino, zxingcpp; '
               'print(numpy.__version__, cv2.__version__)'])
    check('perception Python modules (numpy 1.21, cv2 4.5, openvino, '
          'zxingcpp)', mods.startswith('1.21') and ' 4.5' in mods,
          mods.strip().splitlines()[-1] if mods.strip() else '(none)')
    missing_nav2 = [p for p in NAV2_PACKAGES if p not in pkgs]
    note(f'[{"PASS" if not missing_nav2 else "WARN"}] Nav2 for the autonomous '
         f'run: {"installed" if not missing_nav2 else "missing " + ", ".join(missing_nav2)}')
    iface = sh(['ros2', 'interface', 'show',
                'transfer_interfaces/msg/MotionSimpleCMD'])
    fields = [ln.strip() for ln in iface.splitlines() if ln.strip()]
    check('MotionSimpleCMD fields match our copy',
          fields == EXPECTED_SIMPLE_CMD, ' | '.join(fields))
    stat = os.statvfs(os.path.expanduser('~'))
    free_gb = stat.f_bavail * stat.f_frsize / 1e9
    check(f'free disk >= {MIN_FREE_GB} GB', free_gb >= MIN_FREE_GB,
          f'{free_gb:.1f} GB')

    note('\nInformation (not pass/fail):')
    for label, cmd in [
            ('slam_toolbox version',
             ['dpkg-query', '-W', '-f', '${Version}',
              f'ros-{distro or "humble"}-slam-toolbox']),
            ('/cmd_vel subscribers',
             ['ros2', 'topic', 'info', '-v', '--no-daemon', '/cmd_vel']),
            ('/simple_cmd subscribers',
             ['ros2', 'topic', 'info', '-v', '--no-daemon', '/simple_cmd']),
            ('free -m', ['free', '-m']),
            ('nproc', ['nproc'])]:
        note(f'--- {label}\n{sh(cmd)}')
    note('--- all topics\n' + '\n'.join(topics))

    failed = [n for n, ok in results if not ok]
    note(f'\nResult: {"ALL PASS" if not failed else "FAILED: " + ", ".join(failed)}')
    with open(os.path.join(out, 'checks.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'Written {os.path.join(out, "checks.txt")}')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
