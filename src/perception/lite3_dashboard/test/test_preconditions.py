"""D-A2: tiers and preconditions give the expected enable and confirm result."""

import pytest

from lite3_dashboard.core.commands import by_id, load_commands
from lite3_dashboard.core.preconditions import decide, Snapshot

READY = dict(link_ok=True, nav_running=True, nav_since_boot=True, rec_running=True,
             mission_state=7, mission_started=False, auto_requested=True)


@pytest.fixture()
def ids(cfg):
    return by_id(load_commands(cfg['commands']))


def test_stop_never_blocked(ids):
    for snap in (Snapshot(), Snapshot(link_ok=False, mission_state=1,
                                      mission_started=True)):
        assert decide(ids['stop'], snap).allowed


@pytest.mark.parametrize('cid', ['auto_mode', 'manual_takeover', 'lite3_manual',
                                 'lite3_eai', 'lite3_xai', 'go'])
def test_no_alias_before_our_stack_since_boot(ids, cid):
    d = decide(ids[cid], Snapshot(**{**READY, 'nav_since_boot': False}))
    assert not d.allowed
    assert any('since the robot booted' in b for b in d.blockers)
    # Unknown (no probe yet) blocks too.
    assert not decide(ids[cid], Snapshot(**{**READY, 'nav_since_boot': None})).allowed


def test_go_ready(ids):
    d = decide(ids['go'], Snapshot(**READY))
    assert d.allowed and d.warnings == []


@pytest.mark.parametrize('change,why', [
    ({'nav_running': False}, 'not running'),
    ({'link_ok': False}, 'link'),
    ({'mission_state': 1}, 'EXPLORING'),
])
def test_go_blocked(ids, change, why):
    d = decide(ids['go'], Snapshot(**{**READY, **change}))
    assert not d.allowed and any(why in b for b in d.blockers)


def test_go_warns_without_recording_or_auto(ids):
    d = decide(ids['go'], Snapshot(**{**READY, 'rec_running': False,
                                      'auto_requested': False}))
    assert d.allowed and len(d.warnings) == 2


def test_eai_needs_auto(ids):
    assert not decide(ids['lite3_eai'], Snapshot(**{**READY, 'auto_requested': False})).allowed
    d = decide(ids['lite3_eai'], Snapshot(**READY))
    assert d.allowed and any('stairs' in w for w in d.warnings)


def test_run_lock(ids):
    running = Snapshot(**{**READY, 'mission_state': 1, 'mission_started': True})
    assert running.run_in_progress
    for cid in ('rr_status', 'cpu', 'manual_takeover', 'lite3_manual', 'stop'):
        assert decide(ids[cid], running).allowed, cid
    for cid in ('bringup_down', 'rr_restart', 'auto_mode', 'lite3_eai', 'go',
                'bringup_up_live', 'practice_stairs', 'rec'):
        d = decide(ids[cid], running)
        assert any('run in progress' in b for b in d.blockers), cid
    paused = Snapshot(**{**READY, 'mission_state': 7, 'mission_started': True})
    assert not paused.run_in_progress
    assert decide(ids['bringup_down'], paused).allowed


def test_launch_align_states_and_launch_seq(ids):
    """LAUNCH ALIGN: FINISHING, MANUAL or PAUSED, launch_seq heard, auto requested."""
    ok = {**READY, 'mission_state': 6, 'mission_started': True, 'launch_seen': True}
    d = decide(ids['launch_align'], Snapshot(**ok))
    assert d.allowed                                    # allowed in a run (FINISHING)
    assert any('Auto mode first' in w for w in d.warnings)
    for state in (7, 8):
        assert decide(ids['launch_align'], Snapshot(**{**ok, 'mission_state': state})).allowed
    for state, name in ((1, 'EXPLORING'), (3, 'ON_STAIRS'), (9, 'LAUNCH_ALIGN')):
        d = decide(ids['launch_align'], Snapshot(**{**ok, 'mission_state': state}))
        assert any(f'mission state is {name}' in b for b in d.blockers), state
    d = decide(ids['launch_align'], Snapshot(**{**ok, 'launch_seen': False}))
    assert any('launch_seq' in b for b in d.blockers)
    d = decide(ids['launch_align'], Snapshot(**{**ok, 'auto_requested': False}))
    assert d.allowed and any('auto mode not requested' in w for w in d.warnings)
