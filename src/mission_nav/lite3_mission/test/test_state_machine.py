"""Tests for core/state_machine.py (P3 G1)."""

from lite3_mission.core.state_machine import Event, MissionStateMachine
from lite3_mission.core.states import ContractState as S


def test_starts_paused_and_locked():
    sm = MissionStateMachine()
    assert sm.state == S.PAUSED and sm.locked and not sm.driving


def test_explore_detour_and_finish():
    sm = MissionStateMachine()
    assert sm.handle(Event.START) == S.EXPLORING
    assert not sm.locked and sm.driving
    assert sm.handle(Event.DETOUR_ACCEPTED) == S.APPROACHING
    assert sm.handle(Event.DETOUR_ACCEPTED) is None      # already detouring
    assert sm.handle(Event.DETOUR_ENDED) == S.EXPLORING
    assert sm.handle(Event.EXPLORATION_DONE) == S.PAUSED
    assert sm.locked


def test_stop_and_fault_pause_from_anywhere():
    for event in (Event.STOP, Event.FAULT):
        sm = MissionStateMachine()
        sm.handle(Event.START)
        sm.handle(Event.DETOUR_ACCEPTED)
        assert sm.handle(event) == S.PAUSED
        assert sm.handle(event) is None                  # no repeat change


def test_ignored_events():
    sm = MissionStateMachine()
    assert sm.handle(Event.DETOUR_ACCEPTED) is None
    assert sm.handle(Event.EXPLORATION_DONE) is None
    sm.handle(Event.START)
    assert sm.handle(Event.START) is None
