"""D-A5: the command runner against a local stand-in for the robot."""

import os
import stat

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from python_qt_binding.QtCore import QCoreApplication, QEventLoop, QTimer  # noqa: E402

from lite3_dashboard.core.commands import HostEnv, load_commands, resolve  # noqa: E402
from lite3_dashboard.core.ssh import LocalTarget  # noqa: E402
from lite3_dashboard.ui.runner import Probe, StepRun  # noqa: E402

FAKE_RR = """#!/bin/bash
case "$1" in
  status) echo "stack running (pid 42)"; echo "state: PAUSED" ;;
  hang) sleep 30 ;;
  fail) echo "boom"; exit 3 ;;
  *) echo "rr $*" ;;
esac
"""


@pytest.fixture(scope='module')
def app():
    return QCoreApplication.instance() or QCoreApplication([])


@pytest.fixture()
def ws(tmp_path):
    tools = tmp_path / 'src' / 'mission_nav' / 'tools'
    tools.mkdir(parents=True)
    rr = tools / 'run_robot.sh'
    rr.write_text(FAKE_RR)
    rr.chmod(rr.stat().st_mode | stat.S_IEXEC)
    (tmp_path / 'install').mkdir()
    (tmp_path / 'install' / 'setup.bash').write_text('export FAKE_WS=1\n')
    return HostEnv(str(tmp_path), 77)


def _run(app, steps, timeout_s):
    out, result = [], []
    run = StepRun(steps, LocalTarget().argv, timeout_s)
    run.output.connect(lambda _rid, text: out.append(text))
    loop = QEventLoop()

    def done(_rid, ok, summary):
        result.append((ok, summary))
        loop.quit()

    run.finished.connect(done)
    QTimer.singleShot(20000, loop.quit)
    run.start()
    loop.exec_()
    return ''.join(out), result


def _cmd(steps, timeout_s=10):
    table = [{'id': 's', 'label': 's', 'tier': 'stop', 'steps': [{'rr': 'stop'}],
              'timeout_s': 5},
             {'id': 'x', 'label': 'x', 'tier': 'stack', 'steps': steps,
              'timeout_s': timeout_s}]
    return load_commands(table)[1]


def test_streams_and_succeeds(app, ws):
    text, result = _run(app, resolve(_cmd([{'rr': 'status'}, {'rr': 'go'}]), ws), 10)
    assert result and result[0][0] is True
    assert 'stack running (pid 42)' in text and 'rr go' in text
    assert '$ bash src/mission_nav/tools/run_robot.sh status' in text


def test_environment(app, ws):
    text, result = _run(app, resolve(_cmd([{'shell': 'echo dom=$ROS_DOMAIN_ID '
                                            'fake=$FAKE_WS pwd=$PWD'}]), ws), 10)
    assert result[0][0] is True
    assert 'dom=77 fake=1' in text and f'pwd={ws.workspace}' in text


def test_stops_at_first_failure(app, ws):
    text, result = _run(app, resolve(_cmd([{'rr': 'fail'}, {'rr': 'go'}]), ws), 10)
    assert result[0][0] is False and 'code 3' in result[0][1]
    assert 'boom' in text and 'rr go' not in text


def test_timeout_kills(app, ws):
    text, result = _run(app, resolve(_cmd([{'rr': 'hang'}]), ws), 1.0)
    assert result[0][0] is False and 'timed out' in result[0][1]


def test_probe_callback(app):
    got = []
    loop = QEventLoop()

    def done(ok, text):
        got.append((ok, text))
        loop.quit()

    p = Probe(LocalTarget().argv, 'echo nav=1', 5, done)
    QTimer.singleShot(10000, loop.quit)
    p.run()
    assert p.busy
    loop.exec_()
    assert got == [(True, 'nav=1\n')] and not p.busy


def test_local_steps_use_the_local_runner(app, ws, tmp_path):
    """'local' steps run with the laptop argv, robot steps with the robot argv."""
    table = [{'id': 's', 'label': 's', 'tier': 'stop', 'steps': [{'rr': 'stop'}],
              'timeout_s': 5},
             {'id': 'x', 'label': 'x', 'tier': 'read',
              'steps': [{'rr': 'status'}, {'local': 'echo laptop {robot}'}],
              'timeout_s': 10}]
    cmd = load_commands(table)[1]
    steps = resolve(cmd, ws, {}, ws, {'robot': 'user@1.2.3.4'})
    seen = []

    def robot_argv(script, fresh):
        seen.append('robot')
        return ['bash', '-c', script]

    def laptop_argv(script, fresh):
        seen.append('laptop')
        return ['bash', '-c', script]

    out, result = [], []
    run = StepRun(steps, robot_argv, 10, local_argv_fn=laptop_argv)
    run.output.connect(lambda _rid, text: out.append(text))
    loop = QEventLoop()

    def done(_rid, ok, summary):
        result.append(ok)
        loop.quit()

    run.finished.connect(done)
    QTimer.singleShot(20000, loop.quit)
    run.start()
    loop.exec_()
    assert result == [True] and seen == ['robot', 'laptop']
    assert 'laptop user@1.2.3.4' in ''.join(out)
