"""
run_robot.sh with mocked commands (overnight plan L1, L2).

A fake workspace (its src linked to the real one, a fake install/setup.bash)
puts mock ros2, bash-alias and uptime commands first on PATH; each mock
appends its arguments and the Fast DDS profile it saw to a call log.
Nothing reaches ROS or the robot.
"""

import os
from pathlib import Path
import subprocess

import pytest

HERE = Path(__file__).resolve().parent
SECTION = HERE.parents[1]
RR = SECTION / 'tools' / 'run_robot.sh'
REAL_SRC = SECTION.parents[0]

MOCK_ROS2 = r'''#!/bin/bash
echo "ros2 $* | profile=${FASTRTPS_DEFAULT_PROFILES_FILE:-}" >> "$CALLS"
if [ "$1" = launch ]; then
  echo "Nav2 active"; echo "arena frame published"
  exec sleep 30
fi
if [ "$1" = service ]; then echo "response: success=True"; fi
exit 0
'''
# "bash -ic <alias>" is how run_robot.sh runs the robot's aliases; anything
# else goes to the real bash.
MOCK_BASH = r'''#!/bin/bash
if [ "$1" = -ic ]; then echo "alias $2" >> "$CALLS"; exit 0; fi
exec /bin/bash "$@"
'''
MOCK_UPTIME = r'''#!/bin/bash
[ "$1" = -s ] && { echo "${MOCK_BOOT:-2000-01-01 00:00:00}"; exit 0; }
exec /usr/bin/uptime "$@"
'''


@pytest.fixture
def ws(tmp_path):
    """Fake workspace with mocks; returns (workspace, env, calls file)."""
    root = tmp_path / 'ws'
    (root / 'install').mkdir(parents=True)
    (root / 'src').symlink_to(REAL_SRC)
    mock = tmp_path / 'mock'
    mock.mkdir()
    for name, text in (('ros2', MOCK_ROS2), ('bash', MOCK_BASH),
                       ('uptime', MOCK_UPTIME)):
        f = mock / name
        f.write_text(text)
        f.chmod(0o755)
    (root / 'install' / 'setup.bash').write_text(
        f'export PATH={mock}:$PATH\n')
    calls = tmp_path / 'calls.txt'
    calls.write_text('')
    env = {k: v for k, v in os.environ.items()
           if k not in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'ROBOT_DDS_PROFILE')}
    env.update(MN_WS=str(root), MN_LOGS=str(tmp_path / 'logs'),
               MN_AI_STATE=str(tmp_path / 'ai_state'), CALLS=str(calls),
               MN_READY_TIMEOUT_S='10', MN_MODE_PUB_S='0')
    return root, env, calls


def rr(ws, *args, env=None):
    """Run run_robot.sh in the fake workspace; return (rc, output)."""
    root, base, _ = ws
    e = dict(base, **(env or {}))
    r = subprocess.run(['bash', str(RR), *args], cwd=root, env=e,
                       capture_output=True, text=True, timeout=60)
    return r.returncode, r.stdout + r.stderr


def calls(ws):
    """Lines of the mock call log."""
    return ws[2].read_text().splitlines()


def test_syntax():
    assert subprocess.run(['bash', '-n', str(RR)]).returncode == 0


def test_rec_uses_robot_profile(ws):
    rc, out = rr(ws, 'rec', 'run1')
    assert rc == 0, out
    rr(ws, 'recstop')
    profile = str(ws[0] / 'src' / 'mission_nav' / 'tools' / 'fastdds_robot.xml')
    rec = [c for c in calls(ws) if c.startswith('ros2 bag record')]
    assert rec and rec[0].endswith(f'profile={profile}'), calls(ws)
    assert f'Fast DDS profile: {profile}' in out


def test_up_uses_robot_profile_and_keeps_operator_profile(ws):
    rc, out = rr(ws, 'up')
    assert rc == 0 and 'READY' in out, out
    rr(ws, 'down')
    launch = [c for c in calls(ws) if c.startswith('ros2 launch')]
    assert launch[0].endswith('fastdds_robot.xml'), launch
    ws[2].write_text('')
    rc, out = rr(ws, 'up', env={'FASTRTPS_DEFAULT_PROFILES_FILE': '/x.xml'})
    rr(ws, 'down')
    launch = [c for c in calls(ws) if c.startswith('ros2 launch')]
    assert launch[0].endswith('profile=/x.xml'), launch
    assert 'already set, kept' in out


def test_profile_can_be_switched_off(ws):
    rc, out = rr(ws, 'rec', 'run1', env={'ROBOT_DDS_PROFILE': 'none'})
    rr(ws, 'recstop')
    rec = [c for c in calls(ws) if c.startswith('ros2 bag record')]
    assert rec[0].endswith('profile='), rec
