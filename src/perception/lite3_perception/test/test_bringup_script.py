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


def _finish(tmp_path, ros2_body):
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
    _exe(tools / 'run_robot.sh', '#!/bin/bash\necho "rr $*"\n')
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


def test_finish_fails_without_success(tmp_path):
    out, _ = _finish(tmp_path, "echo 'waiting for service to become available...'\n")
    assert out.returncode != 0
