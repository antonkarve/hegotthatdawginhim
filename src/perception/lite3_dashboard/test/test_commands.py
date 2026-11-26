"""D-A2: command table, argument validation and quoting."""

import shlex

import pytest

import os
import subprocess
import time

from lite3_dashboard.core.commands import (
    _alias_script, BRINGUP, by_id, CommandError, HostEnv, load_commands, resolve, RR)
from lite3_dashboard.core.ssh import LocalTarget, SshTarget

ENV = HostEnv('~/hegotthatdawginhim', 9)
LAPTOP = HostEnv('/home/me/hegotthatdawginhim', 9)
CONTEXT = {'robot': 'user@192.168.1.79', 'date': '20261126',
           'rviz': '/opt/share/arena.rviz', 'arena': 'A'}
ARENA_B = {'arena': 'B'}


def test_table_loads(cfg):
    cmds = load_commands(cfg['commands'])
    ids = by_id(cmds)
    # No confirmations since 2026-11-26 (owner): every button runs on one click.
    assert not hasattr(ids['go'], 'confirm')
    assert ids['stop'].tier == 'stop'
    assert ids['go'].tier == 'motion'
    assert ids['bringup_up_live'].tier == 'live'
    for cid in ('auto_mode', 'manual_takeover', 'lite3_manual', 'lite3_eai',
                'lite3_xai'):
        assert ids[cid].tier == 'mode'
        assert 'nav_since_boot' in ids[cid].requires
    assert ids['manual_takeover'].allowed_in_run
    assert not ids['go'].allowed_in_run


def test_every_command_resolves(cfg):
    for c in load_commands(cfg['commands']):
        steps = resolve(c, ENV, {p.name: ('3' if p.kind == 'int' else 'run1')
                                 for p in c.params}, LAPTOP, CONTEXT)
        assert steps
        for s in steps:
            if s.local:
                assert s.script.startswith('cd /home/me/hegotthatdawginhim && ')
            else:
                assert s.script.startswith('cd "$HOME"/hegotthatdawginhim && '
                                           'export ROS_DOMAIN_ID=9 && ')
            # Each script is valid shell.
            shlex.split(s.script)


def test_expected_lines(cfg):
    ids = by_id(load_commands(cfg['commands']))
    assert [s.label for s in resolve(ids['stop'], ENV)] == [f'{RR} stop']
    assert [s.label for s in resolve(ids['bringup_up_live'], ENV,
                                     context=ARENA_B)] == \
        [f'{BRINGUP} up -- dry_run:=false arena:=B']
    labels = [s.label for s in resolve(ids['auto_mode'], ENV)]
    assert labels[0].startswith('timeout 15 ros2 topic pub -r 2 -t 6 /simple_cmd ')
    assert '553716739' in labels[0]
    assert labels[1] == "bash -ic lite3_auto"
    labels = [s.label for s in resolve(ids['manual_takeover'], ENV)]
    assert labels[0] == f'{RR} manual'
    assert labels[1].startswith('timeout 15 ros2 topic pub -r 2 -t 6 /simple_cmd ')
    assert '553716738' in labels[1]
    assert labels[2] == 'bash -ic lite3_manual'
    assert [s.label for s in resolve(ids['rec'], ENV, {'name': 'run_2'})] == \
        [f'{RR} rec run_2']
    assert [s.label for s in resolve(ids['practice_curtain'], ENV,
                                     {'i': '1', 'j': '0', 'k': '2', 'l': '-1'})] == \
        [f'{RR} curtain 1 0 2 -1']


def test_finish_button(cfg):
    """Final submissions and the robot's stop on one click, also during a run."""
    ids = by_id(load_commands(cfg['commands']))
    c = ids['finish']
    assert c.tier == 'mode'
    assert c.allowed_in_run
    assert [s.label for s in resolve(c, ENV)] == [f'{BRINGUP} finish']


@pytest.mark.parametrize('bad', ['run1; rm -rf ~', '$(reboot)', 'a b', '', 'x' * 65,
                                 '`id`', 'run|1'])
def test_word_injection_rejected(cfg, bad):
    ids = by_id(load_commands(cfg['commands']))
    with pytest.raises(CommandError):
        resolve(ids['rec'], ENV, {'name': bad})


@pytest.mark.parametrize('bad', ['1.5', '1;2', '', 'one', '1000'])
def test_int_rejected(cfg, bad):
    ids = by_id(load_commands(cfg['commands']))
    with pytest.raises(CommandError):
        resolve(ids['practice_stairs'], ENV, {'i': bad, 'j': '0'})


def _one(**kw):
    e = {'id': 'x', 'label': 'x', 'tier': 'read', 'steps': [{'rr': 'status'}],
         'timeout_s': 5}
    e.update(kw)
    return [{'id': 's', 'label': 's', 'tier': 'stop', 'steps': [{'rr': 'stop'}],
             'timeout_s': 5}, e]


@pytest.mark.parametrize('kw', [
    {'tier': 'bogus'},
    {'steps': [{'nope': 'x'}]},
    {'steps': [{'rr': 'a', 'shell': 'b'}]},
    {'steps': [{'alias': 'lite3_auto; reboot'}]},
    {'steps': [{'rr': 'rec {name}'}]},
    {'steps': []},
    {'params': [{'name': 'n', 'kind': 'float'}]},
])
def test_bad_definitions(kw):
    with pytest.raises(CommandError):
        load_commands(_one(**kw))


def test_table_needs_stop():
    with pytest.raises(CommandError):
        load_commands(_one()[1:])


def test_ssh_argv_quotes_script_once():
    t = SshTarget(user='user', address='192.168.1.79')
    script = "echo 'a b' && echo \"$HOME\""
    argv = t.argv(script)
    assert argv[0] == 'ssh' and argv[-2] == 'user@192.168.1.79'
    assert 'BatchMode=yes' in argv and 'ControlMaster=auto' in argv
    # The remote login shell splits the last argument back into bash -c <script>.
    assert shlex.split(argv[-1]) == ['bash', '-c', script]
    fresh = t.argv(script, fresh=True)
    assert 'ControlPath=none' in fresh and 'ControlMaster=auto' not in fresh


def test_local_argv():
    assert LocalTarget().argv('echo hi') == ['bash', '-c', 'echo hi']


def test_laptop_commands(cfg):
    ids = by_id(load_commands(cfg['commands']))
    deploy = resolve(ids['deploy'], ENV, {}, LAPTOP, CONTEXT)
    assert len(deploy) == 1 and deploy[0].local
    assert deploy[0].label == ('(laptop) ROBOT=user@192.168.1.79 bash '
                               'src/mission_nav/tools/deploy_robot.sh')
    logs = resolve(ids['copy_logs'], ENV, {}, LAPTOP, CONTEXT)[0]
    assert logs.local and 'user@192.168.1.79:~/mn_logs/' in logs.label
    assert '~/robot_logs/20261126/mn_logs/' in logs.label
    shlex.split(logs.script)
    rviz = resolve(ids['rviz'], ENV, {}, LAPTOP, CONTEXT)[0]
    assert 'rviz2 -d /opt/share/arena.rviz' in rviz.label
    # Without a laptop workspace or a context value: refused, not guessed.
    with pytest.raises(CommandError):
        resolve(ids['deploy'], ENV, {}, None, CONTEXT)
    with pytest.raises(CommandError):
        resolve(ids['deploy'], ENV, {}, LAPTOP, {})
    # Context values are quoted like operator input.
    evil = resolve(ids['deploy'], ENV, {}, LAPTOP, {'robot': 'a; reboot'})[0]
    assert "ROBOT='a; reboot'" in evil.label


def test_workstation_bringup_commands(cfg):
    """The compute:=workstation bring-ups: stack tier, the live one in the live tier."""
    ids = by_id(load_commands(cfg['commands']))
    assert ids['bringup_up_workstation'].tier == 'stack'
    assert ids['bringup_up_workstation_no_side'].tier == 'stack'
    assert ids['bringup_up_workstation_live'].tier == 'live'
    assert [s.label for s in resolve(ids['bringup_up_workstation'], ENV)] == \
        [f'{BRINGUP} up --workstation']
    assert [s.label for s in resolve(ids['bringup_up_workstation_live'],
                                     ENV, context=ARENA_B)] == \
        [f'{BRINGUP} up --workstation -- dry_run:=false arena:=B']


def test_no_side_camera_contingency(cfg):
    """Without side cameras: a check, and LIVE bring-ups, alone and with the workstation."""
    ids = by_id(load_commands(cfg['commands']))
    assert ids['bringup_check_no_side'].tier == 'read'
    assert [s.label for s in resolve(ids['bringup_check_no_side'], ENV)] == \
        [f'{BRINGUP} check --no-side-cameras']
    assert ids['bringup_up_no_side_live'].tier == 'live'
    assert [s.label for s in resolve(ids['bringup_up_no_side_live'], ENV,
                                     context=ARENA_B)] == \
        [f'{BRINGUP} up --no-side-cameras -- dry_run:=false arena:=B']
    assert ids['bringup_up_workstation_no_side_live'].tier == 'live'
    assert [s.label for s in resolve(ids['bringup_up_workstation_no_side_live'], ENV,
                                     context=ARENA_B)] == \
        [f'{BRINGUP} up --no-side-cameras --workstation -- dry_run:=false arena:=B']


def test_live_bringups_take_the_arena(cfg):
    """Every LIVE bring-up passes the selected arena; none runs without one."""
    ids = by_id(load_commands(cfg['commands']))
    live = [c for c in ids.values() if c.tier == 'live']
    assert len(live) == 4
    for c in live:
        (step,) = resolve(c, ENV, context={'arena': 'A'})
        assert step.label.endswith('dry_run:=false arena:=A')
        with pytest.raises(CommandError):
            resolve(c, ENV)
    assert cfg['scoring'] == {'arenas': ['A', 'B'], 'default_arena': 'A'}


@pytest.mark.parametrize('kind,ok', [('alias', False), ('mode_alias', True)])
def test_hanging_alias_is_killed(tmp_path, kind, ok):
    """An alias that never returns ends at the limit; only a mode_alias passes."""
    (tmp_path / '.bashrc').write_text("alias lite3_hang='sleep 30'\n")
    env = HostEnv(str(tmp_path), 9, alias_timeout_s=1, alias_kill_after_s=1)
    t0 = time.monotonic()
    r = subprocess.run(['bash', '-c', _alias_script(kind, 'lite3_hang', env)],
                       env={**os.environ, 'HOME': str(tmp_path)},
                       capture_output=True, text=True, timeout=20)
    assert time.monotonic() - t0 < 5
    assert (r.returncode == 0) == ok
    if ok:
        assert 'WARNING: lite3_hang did not finish' in r.stdout


def test_alias_runs_from_bashrc(tmp_path):
    """The alias is expanded from ~/.bashrc although stdin is /dev/null."""
    (tmp_path / '.bashrc').write_text("alias lite3_ok='echo alias-ran'\n")
    env = HostEnv(str(tmp_path), 9)
    r = subprocess.run(['bash', '-c', _alias_script('alias', 'lite3_ok', env)],
                       env={**os.environ, 'HOME': str(tmp_path)},
                       capture_output=True, text=True, timeout=20)
    assert r.returncode == 0
    assert 'alias-ran' in r.stdout
