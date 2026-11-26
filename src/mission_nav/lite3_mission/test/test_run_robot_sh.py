"""
run_robot.sh with mocked commands (overnight plan L1, L2).

A fake workspace (its src linked to the real one, a fake install/setup.bash)
puts mock ros2, bash-alias and uptime commands first on PATH; each mock
appends its arguments and the Fast DDS profile it saw to a call log.
Nothing reaches ROS or the robot.
"""

import datetime
import os
from pathlib import Path
import subprocess
import time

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
               MN_HI_STEP=str(tmp_path / 'hi_step_run'),
               MN_READY_TIMEOUT_S='10')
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


MANUAL = 'cmd_code: 553716738'
AUTO = 'cmd_code: 553716739'


def _launch_log(ws, when: datetime.datetime):
    logs = Path(ws[1]['MN_LOGS'])
    logs.mkdir(parents=True, exist_ok=True)
    (logs / f'launch_{when:%Y%m%d_%H%M%S}.log').write_text('')


def _boot(when: datetime.datetime):
    return {'MOCK_BOOT': f'{when:%Y-%m-%d %H:%M:%S}'}


def test_mode_refused_without_stack_since_boot(ws):
    now = datetime.datetime.now()
    for cmd in ('manual-mode', 'auto-mode'):
        rc, out = rr(ws, cmd, env=_boot(now))
        assert rc == 1 and 'REFUSED' in out, out
    # A launch log from before the boot does not count.
    _launch_log(ws, now - datetime.timedelta(hours=1))
    rc, out = rr(ws, 'auto-mode', env=_boot(now - datetime.timedelta(minutes=5)))
    assert rc == 1 and 'REFUSED' in out, out
    assert calls(ws) == [], calls(ws)


def test_manual_mode_order_and_code(ws):
    now = datetime.datetime.now()
    _launch_log(ws, now)
    rc, out = rr(ws, 'manual-mode', env=_boot(now - datetime.timedelta(hours=1)))
    assert rc == 0, out
    c = calls(ws)
    assert len(c) == 3, c
    assert c[0].startswith('ros2 service call /mission_nav/manual '), c
    assert c[1].startswith('ros2 topic pub -r 2 -t 6 /simple_cmd '
                           'transfer_interfaces/msg/MotionSimpleCMD'), c
    assert MANUAL in c[1] and AUTO not in ' '.join(c), c
    assert c[2] == 'alias lite3_manual', c
    assert 'App shows manual mode' in out


def test_auto_mode_order_and_code(ws):
    now = datetime.datetime.now()
    _launch_log(ws, now)
    rc, out = rr(ws, 'auto-mode', env=_boot(now - datetime.timedelta(hours=1)))
    assert rc == 0, out
    c = calls(ws)
    assert len(c) == 2, c
    assert c[0].startswith('ros2 topic pub -r 2 -t 6 /simple_cmd ') and AUTO in c[0], c
    assert MANUAL not in c[0]
    assert c[1] == 'alias lite3_auto', c


def test_mode_allowed_by_running_stack_started_after_boot(ws):
    rc, out = rr(ws, 'up')
    assert rc == 0, out
    try:
        for f in Path(ws[1]['MN_LOGS']).glob('launch_*.log'):
            f.unlink()
        ws[2].write_text('')
        boot = datetime.datetime.now() - datetime.timedelta(minutes=10)
        rc, out = rr(ws, 'auto-mode', env=_boot(boot))
        assert rc == 0 and 'alias lite3_auto' in calls(ws), out
    finally:
        rr(ws, 'down')


def test_restart_warns_once_a_run_has_begun(ws):
    rc, out = rr(ws, 'up')
    assert rc == 0, out
    try:
        rc, out = rr(ws, 'restart')
        assert rc == 0 and 'WARNING' not in out, out
        log = sorted(Path(ws[1]['MN_LOGS']).glob('launch_*.log'))[-1]
        with open(log, 'a') as f:
            f.write('[mission_control]: mission start announced\n')
        rc, out = rr(ws, 'restart')
        assert rc == 0, out
        assert 'WARNING: a run has begun' in out and 'READY' in out, out
    finally:
        rr(ws, 'down')


@pytest.mark.parametrize('cmd, service', [('finish', 'finish'),
                                          ('launch-align', 'launch_align')])
def test_finish_and_launch_align_call_their_service(ws, cmd, service):
    rc, out = rr(ws, cmd)
    assert rc == 0, out
    c = calls(ws)
    assert len(c) == 1, c
    assert c[0].startswith(f'ros2 service call /mission_nav/{service} '
                           'std_srvs/srv/Trigger'), c


def test_hi_step_is_kept_for_the_next_up_and_switched_in_a_running_stack(ws):
    # Without a stack: remembered only.
    rc, out = rr(ws, 'hi-step', 'on')
    assert rc == 0 and 'high-step gait: true' in out, out
    assert 'applies at the next rr up' in out
    assert not [c for c in calls(ws) if 'service call' in c]
    rc, out = rr(ws, 'up')
    assert rc == 0 and 'READY' in out and 'high-step gait' in out, out
    launch = [c for c in calls(ws) if c.startswith('ros2 launch')]
    assert ' hi_step_run:=true' in launch[0], launch
    # With the stack running: the service as well.
    rc, out = rr(ws, 'hi-step', 'off')
    c = [c for c in calls(ws) if 'service call' in c]
    assert c and c[-1].startswith(
        'ros2 service call /mission_nav/hi_step_run std_srvs/srv/SetBool '
        '{data: false}'), c
    rr(ws, 'down')
    ws[2].write_text('')
    rc, out = rr(ws, 'up')
    rr(ws, 'down')
    launch = [c for c in calls(ws) if c.startswith('ros2 launch')]
    assert 'hi_step_run' not in launch[0], launch
    rc, out = rr(ws, 'hi-step', 'sideways')
    assert rc == 2


def test_up_starts_launch_seq_once_ready_and_down_stops_it(ws):
    rc, out = rr(ws, 'up')
    assert rc == 0 and 'READY' in out and 'launch_seq started' in out, out
    launch = []
    for _ in range(50):             # the launch runs in the background
        launch = [c for c in calls(ws) if c.startswith('ros2 launch')]
        if len(launch) >= 2:
            break
        time.sleep(0.1)
    assert launch[0].startswith('ros2 launch lite3_mission ')
    assert launch[1].startswith(
        'ros2 launch lite3_launch_seq launch_seq.launch.py | '), launch
    # With rr's Fast DDS profile, as the stack.
    assert launch[1].endswith('fastdds_robot.xml'), launch
    logs = Path(ws[1]['MN_LOGS'])
    assert (logs / 'launch_seq.pid').exists()
    # Its log must not be taken for the stack's (launch_*.log).
    assert len(list(logs.glob('launch_*.log'))) == 1
    assert len(list(logs.glob('lseq_*.log'))) == 1
    rc, out = rr(ws, 'status')
    assert 'launch_seq running' in out, out
    # Not twice.
    rc, out = rr(ws, 'launch-seq', 'up')
    assert 'already running' in out
    rc, out = rr(ws, 'down')
    assert not (logs / 'launch_seq.pid').exists()
    # Switched off, or stopped by hand.
    ws[2].write_text('')
    rc, out = rr(ws, 'up', env={'MN_LAUNCH_SEQ': '0'})
    assert rc == 0 and 'launch_seq started' not in out, out
    assert len([c for c in calls(ws) if c.startswith('ros2 launch')]) == 1
    rc, out = rr(ws, 'launch-seq', 'status')
    assert 'launch_seq NOT running' in out
    rr(ws, 'down')


def test_launch_seq_is_not_started_in_launch_align(ws):
    logs = Path(ws[1]['MN_LOGS'])
    logs.mkdir(parents=True, exist_ok=True)
    (logs / 'launch_20990101_000000.log').write_text(
        '[mission_control]: mission state: PAUSED\n'
        '[mission_control]: mission state: LAUNCH_ALIGN\n')
    rc, out = rr(ws, 'launch-seq', 'up')
    assert rc == 1 and 'NOT started' in out, out
    assert not [c for c in calls(ws) if c.startswith('ros2 launch')]


def test_usage_lists_the_new_commands_and_ends_at_the_launch_args(ws):
    rc, out = rr(ws, 'no-such-command')
    assert rc == 2
    assert 'run_robot.sh finish' in out and 'run_robot.sh launch-align' in out
    assert 'run_robot.sh hi-step on|off|status' in out
    assert 'run_robot.sh launch-seq up|down|status' in out
    assert out.rstrip().endswith('run_robot.sh up stairs_gait:=false'), out
    assert 'set -u' not in out
