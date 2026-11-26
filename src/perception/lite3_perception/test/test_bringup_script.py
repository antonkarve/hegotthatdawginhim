"""
tools/bringup.sh: the preflight without side cameras, and finish.

Runs "bringup.sh check" in a stand-in workspace with ros2 and curl stubbed,
so nothing starts and nothing is reached on the network. Needs a machine
without /dev/camera1 and /dev/camera2 (any development machine); skipped
where the side cameras exist.
"""

import os
import stat
import subprocess

import pytest

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      'tools', 'bringup.sh')


def _exe(path, text):
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


@pytest.fixture()
def fake_ws(tmp_path):
    if os.path.exists('/dev/camera1') or os.path.exists('/dev/camera2'):
        pytest.skip('side camera devices present on this machine')
    ws = tmp_path / 'ws'
    (ws / 'install').mkdir(parents=True)
    (ws / 'install' / 'setup.bash').write_text('')
    tools = ws / 'src' / 'mission_nav' / 'tools'
    tools.mkdir(parents=True)
    _exe(tools / 'run_robot.sh', '#!/bin/bash\necho "rr $*"\n')
    stubs = tmp_path / 'bin'
    stubs.mkdir()
    for name in ('ros2', 'curl'):
        _exe(stubs / name, '#!/bin/bash\nexit 0\n')
    env = dict(os.environ, PATH=f'{stubs}:{os.environ["PATH"]}', ROS_DOMAIN_ID='9',
               LITE3_VLM_KEYFILE=str(tmp_path / 'no_key.env'))
    return ws, env


def _check(fake_ws, *args):
    ws, env = fake_ws
    out = subprocess.run(['bash', SCRIPT, 'check', *args], cwd=ws, env=env,
                         capture_output=True, text=True, timeout=60)
    return out.stdout


def test_missing_side_cameras_fail_by_default(fake_ws):
    out = _check(fake_ws)
    for c in (1, 2):
        assert f'FAIL  /dev/camera{c} does not open read-write' in out
    assert 'or bringup.sh up --no-side-cameras' in out


def test_missing_side_cameras_warn_with_no_side_cameras(fake_ws):
    out = _check(fake_ws, '--no-side-cameras')
    for c in (1, 2):
        assert f'WARN  /dev/camera{c} does not open read-write' in out
        assert f'FAIL  /dev/camera{c}' not in out
    assert 'running without side cameras' in out


RR_FINISHED = ("echo \"std_srvs.srv.Trigger_Response(success=True, "
               "message='finished: stopped, lock set')\"\n")
RR_REFUSED = ("echo \"std_srvs.srv.Trigger_Response(success=False, "
              "message='not allowed in ON_STAIRS')\"\n")


def _finish(tmp_path, ros2_body, rr_body=RR_FINISHED):
    # bringup.sh sources ROS, which puts the real ros2 first on PATH; the
    # stand-in install/setup.bash is sourced last and puts the stub back.
    stubs = tmp_path / 'finish_bin'
    stubs.mkdir()
    _exe(stubs / 'ros2', '#!/bin/bash\necho "$*" > "$(dirname "$0")/args"\n' + ros2_body)
    ws = tmp_path / 'ws'
    (ws / 'install').mkdir(parents=True)
    (ws / 'install' / 'setup.bash').write_text(f'PATH="{stubs}:$PATH"\n')
    tools = ws / 'src' / 'mission_nav' / 'tools'
    tools.mkdir(parents=True)
    _exe(tools / 'run_robot.sh', '#!/bin/bash\necho "rr $*" >> "$(dirname "$0")/rr_calls"\n'
         + rr_body)
    out = subprocess.run(['bash', SCRIPT, 'finish'], cwd=ws,
                         env=dict(os.environ, ROS_DOMAIN_ID='9'),
                         capture_output=True, text=True, timeout=30)
    return out, (stubs / 'args').read_text().strip()


def test_finish_calls_the_reporter_service(tmp_path):
    out, args = _finish(tmp_path, (
        "echo 'response:'\n"
        "echo \"std_srvs.srv.Trigger_Response(success=True, "
        "message='final submissions made')\"\n"))
    assert args == 'service call /perception/finish std_srvs/srv/Trigger {}'
    assert out.returncode == 0
    assert 'final submissions made' in out.stdout
    # One button (Anton, 2026-11-26): the robot is stopped too, after the flush.
    assert out.stdout.index('final submissions made') < \
        out.stdout.index('finished: stopped, lock set')
    assert (tmp_path / 'ws' / 'src' / 'mission_nav' / 'tools' / 'rr_calls').read_text() \
        == 'rr finish\n'


def test_finish_fails_without_success(tmp_path):
    out, _ = _finish(tmp_path, "echo 'waiting for service to become available...'\n")
    assert out.returncode != 0
    # The robot is still stopped when perception does not answer.
    assert 'finished: stopped, lock set' in out.stdout


def test_finish_fails_when_the_robot_refuses(tmp_path):
    out, _ = _finish(tmp_path, (
        "echo \"std_srvs.srv.Trigger_Response(success=True, "
        "message='final submissions made')\"\n"), rr_body=RR_REFUSED)
    assert out.returncode != 0
    assert 'final submissions made' in out.stdout
    assert 'FAIL  rr finish did not end the run' in out.stdout


# reset and reporting --------------------------------------------------------

def _rig(tmp_path, ros2_body='exit 0\n'):
    """Stand-in workspace: rr and ros2 log their calls; returns (ws, env, logs)."""
    stubs = tmp_path / 'stub_bin'
    stubs.mkdir()
    calls = tmp_path / 'calls'
    _exe(stubs / 'ros2', f'#!/bin/bash\necho "ros2 $*" >> {calls}\n'
         'if [ "$1" = launch ]; then exec sleep 30; fi\n' + ros2_body)
    ws = tmp_path / 'ws'
    (ws / 'install').mkdir(parents=True)
    (ws / 'install' / 'setup.bash').write_text(f'PATH="{stubs}:$PATH"\n')
    tools = ws / 'src' / 'mission_nav' / 'tools'
    tools.mkdir(parents=True)
    _exe(tools / 'run_robot.sh', f'#!/bin/bash\necho "rr $*" >> {calls}\necho "rr $*"\n')
    logs = tmp_path / 'mn_logs'
    logs.mkdir()
    env = dict(os.environ, ROS_DOMAIN_ID='9', MN_LOGS=str(logs),
               LITE3_PERCEPTION_START_WAIT_S='1', ROBOT_DDS_PROFILE='none',
               LITE3_VLM_KEYFILE=str(tmp_path / 'no_key.env'))
    return ws, env, logs, calls


def _save_up(logs, nav=(), per=(), no_side=0):
    # As "up" saves it: declare -p of its options and arguments.
    nav_s = ' '.join(f'"{a}"' for a in nav)
    per_s = ' '.join(f'"{a}"' for a in per)
    subprocess.run(['bash', '-c', f'NO_SIDE={no_side}; WORKSTATION=0; '
                    f'nav=({nav_s}); per=({per_s}); '
                    f'declare -p NO_SIDE WORKSTATION nav per > {logs}/bringup_last_up.sh'],
                   check=True)


def _run(ws, env, *args, timeout=60):
    return subprocess.run(['bash', SCRIPT, *args], cwd=ws, env=env,
                          capture_output=True, text=True, timeout=timeout)


def _calls(calls):
    return calls.read_text().splitlines() if calls.exists() else []


def test_reset_refused_without_a_saved_up(tmp_path):
    ws, env, logs, calls = _rig(tmp_path)
    out = _run(ws, env, 'reset')
    assert out.returncode != 0
    assert 'REFUSED: no saved bring-up' in out.stdout
    assert _calls(calls) == []


def test_reset_refused_after_go(tmp_path):
    ws, env, logs, calls = _rig(tmp_path)
    _save_up(logs)
    (logs / 'launch_20261127_090000.log').write_text(
        '[mission_control-1] [INFO] mission start announced\n')
    out = _run(ws, env, 'reset')
    assert out.returncode != 0
    assert 'REFUSED: GO has been given' in out.stdout
    assert _calls(calls) == []


def test_reset_restarts_nav_and_perception_with_the_last_arguments(tmp_path):
    ws, env, logs, calls = _rig(tmp_path)
    _save_up(logs, nav=['stairs_gait:=false'], per=['dry_run:=false', 'arena:=B'])
    (logs / 'launch_20261127_090000.log').write_text('Nav2 active\n')
    old = subprocess.Popen(['sleep', '60'], start_new_session=True)
    (logs / 'perception.pid').write_text(str(old.pid))
    cams = subprocess.Popen(['sleep', '60'], start_new_session=True)
    (logs / 'side_cameras.pid').write_text(str(cams.pid))
    try:
        out = _run(ws, env, 'reset')
        assert old.wait(timeout=5) is not None          # old perception stopped
        assert cams.poll() is None                      # side cameras kept
        c = _calls(calls)
        restart = c.index('rr restart stairs_gait:=false')
        launch = next(i for i, x in enumerate(c) if x.startswith('ros2 launch'))
        assert restart < launch
        assert c[launch] == ('ros2 launch lite3_perception perception.launch.py '
                             'dry_run:=true dry_run:=false arena:=B')
        assert 'side_cameras' not in ' '.join(c)
        new_pid = int((logs / 'perception.pid').read_text())
        assert new_pid != old.pid
        assert '== perception nodes start' in out.stdout
    finally:
        cams.kill()
        pid_file = logs / 'perception.pid'
        if pid_file.exists():
            subprocess.run(['kill', '--', f'-{pid_file.read_text().strip()}'])


def test_reset_after_run_allowed_with_the_flag(tmp_path):
    ws, env, logs, calls = _rig(tmp_path)
    _save_up(logs)
    (logs / 'launch_20261127_090000.log').write_text('mission start announced\n')
    try:
        out = _run(ws, env, 'reset', '--after-run')
        assert 'REFUSED' not in out.stdout
        assert 'rr restart' in _calls(calls)
    finally:
        pid_file = logs / 'perception.pid'
        if pid_file.exists():
            subprocess.run(['kill', '--', f'-{pid_file.read_text().strip()}'])


@pytest.mark.parametrize('word,value', [('on', 'true'), ('off', 'false')])
def test_reporting_calls_the_switch(tmp_path, word, value):
    ws, env, logs, calls = _rig(tmp_path, (
        "echo \"std_srvs.srv.SetBool_Response(success=True, "
        "message='reporting x')\"\n"))
    out = _run(ws, env, 'reporting', word)
    assert out.returncode == 0
    assert _calls(calls) == [
        'ros2 service call /perception/set_reporting std_srvs/srv/SetBool '
        f'{{data: {value}}}']


def test_reporting_fails_without_success(tmp_path):
    ws, env, logs, calls = _rig(tmp_path, "echo 'waiting for service...'\n")
    assert _run(ws, env, 'reporting', 'off').returncode != 0


def test_reporting_status_reads_the_latched_topic(tmp_path):
    ws, env, logs, calls = _rig(tmp_path, "echo \"data: 'off (operator)'\"\necho ---\n")
    out = _run(ws, env, 'reporting', 'status')
    assert 'reporting: off (operator)' in out.stdout
