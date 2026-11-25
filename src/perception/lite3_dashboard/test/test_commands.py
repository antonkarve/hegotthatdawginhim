"""D-A2: command table, argument validation and quoting."""

import shlex

import pytest

from lite3_dashboard.core.commands import (
    BRINGUP, by_id, CommandError, HostEnv, load_commands, resolve, RR)
from lite3_dashboard.core.ssh import LocalTarget, SshTarget

ENV = HostEnv('~/hegotthatdawginhim', 9)


def test_table_loads(cfg):
    cmds = load_commands(cfg['commands'])
    ids = by_id(cmds)
    assert ids['stop'].tier == 'stop' and ids['stop'].confirm == ''
    assert ids['go'].confirm == 'GO'
    assert ids['bringup_up_live'].confirm == 'LIVE'
    for cid in ('auto_mode', 'manual_takeover', 'lite3_manual', 'lite3_eai',
                'lite3_xai'):
        assert ids[cid].tier == 'mode'
        assert 'nav_since_boot' in ids[cid].requires
    assert ids['manual_takeover'].allowed_in_run
    assert not ids['go'].allowed_in_run


def test_every_command_resolves(cfg):
    for c in load_commands(cfg['commands']):
        steps = resolve(c, ENV, {p.name: ('3' if p.kind == 'int' else 'run1')
                                 for p in c.params})
        assert steps
        for s in steps:
            assert s.script.startswith('cd "$HOME"/hegotthatdawginhim && '
                                       'export ROS_DOMAIN_ID=9 && ')
            # Each script is valid shell.
            shlex.split(s.script)


def test_expected_lines(cfg):
    ids = by_id(load_commands(cfg['commands']))
    assert [s.label for s in resolve(ids['stop'], ENV)] == [f'{RR} stop']
    assert [s.label for s in resolve(ids['bringup_up_live'], ENV)] == \
        [f'{BRINGUP} up -- dry_run:=false']
    labels = [s.label for s in resolve(ids['auto_mode'], ENV)]
    assert labels[0].startswith('ros2 topic pub -r 2 -t 6 /simple_cmd ')
    assert '553716739' in labels[0]
    assert labels[1] == "bash -ic lite3_auto"
    assert [s.label for s in resolve(ids['manual_takeover'], ENV)] == \
        [f'{RR} manual', 'bash -ic lite3_manual']
    assert [s.label for s in resolve(ids['rec'], ENV, {'name': 'run_2'})] == \
        [f'{RR} rec run_2']
    assert [s.label for s in resolve(ids['practice_curtain'], ENV,
                                     {'i': '1', 'j': '0', 'k': '2', 'l': '-1'})] == \
        [f'{RR} curtain 1 0 2 -1']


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
