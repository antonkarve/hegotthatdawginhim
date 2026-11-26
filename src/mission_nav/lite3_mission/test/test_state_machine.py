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


def test_finishing_locks_only_once_in_the_final_cell():
    sm = MissionStateMachine()
    assert not sm.mark_finished()                        # not FINISHING
    sm.handle(Event.START)
    assert sm.handle(Event.FINAL_GOAL) == S.FINISHING
    assert sm.driving and not sm.locked
    assert sm.mark_finished()
    assert sm.state == S.FINISHING and sm.locked and not sm.driving


def test_failed_final_goal_returns_to_exploring():
    sm = MissionStateMachine()
    sm.handle(Event.START)
    sm.handle(Event.FINAL_GOAL)
    assert sm.handle(Event.FINAL_FAILED) == S.EXPLORING
    assert sm.driving


def test_stairs_crossing_and_back_to_exploring():
    sm = MissionStateMachine()
    sm.handle(Event.START)
    assert sm.handle(Event.STAIRS_START) == S.ON_STAIRS
    assert sm.driving and not sm.locked                  # behaviour drives
    assert sm.handle(Event.DETOUR_ACCEPTED) is None
    assert sm.handle(Event.STAIRS_DONE) == S.EXPLORING


def test_manual_from_anywhere_locks_and_start_resumes():
    for setup in ([], [Event.START], [Event.START, Event.STAIRS_START],
                  [Event.START, Event.FINAL_GOAL]):
        sm = MissionStateMachine()
        for e in setup:
            sm.handle(e)
        assert sm.handle(Event.MANUAL) == S.MANUAL
        assert sm.locked and not sm.driving
        assert sm.handle(Event.START) == S.EXPLORING
    sm = MissionStateMachine()
    sm.handle(Event.START)
    sm.handle(Event.FINAL_GOAL)
    sm.mark_finished()
    assert sm.handle(Event.MANUAL) == S.MANUAL           # reposition by hand
    assert sm.handle(Event.STOP) == S.PAUSED and not sm.finished


def test_terrain_and_curtain_states():
    m = MissionStateMachine()
    m.handle(Event.START)
    assert m.handle(Event.TERRAIN_START) == S.ON_TERRAIN
    assert m.driving and not m.locked
    assert m.handle(Event.TERRAIN_DONE) == S.EXPLORING
    assert m.handle(Event.CURTAIN_START) == S.PUSHING_CURTAIN
    assert m.driving and not m.locked
    assert m.handle(Event.CURTAIN_DONE) == S.EXPLORING
    # Only from EXPLORING; a fault during either ends PAUSED.
    assert m.handle(Event.TERRAIN_DONE) is None
    m.handle(Event.TERRAIN_START)
    assert m.handle(Event.CURTAIN_START) is None
    assert m.handle(Event.FAULT) == S.PAUSED and m.locked


def _in(state: S) -> MissionStateMachine:
    """Return a state machine put in the given state by its own events."""
    sm = MissionStateMachine()
    path = {
        S.PAUSED: [],
        S.EXPLORING: [Event.START],
        S.APPROACHING: [Event.START, Event.DETOUR_ACCEPTED],
        S.FINISHING: [Event.START, Event.FINAL_GOAL],
        S.MANUAL: [Event.MANUAL],
        S.ON_STAIRS: [Event.START, Event.STAIRS_START],
        S.ON_TERRAIN: [Event.START, Event.TERRAIN_START],
        S.PUSHING_CURTAIN: [Event.START, Event.CURTAIN_START],
    }[state]
    for e in path:
        sm.handle(e)
    assert sm.state == state
    return sm


def test_operator_finish_stops_and_locks_where_allowed():
    for state in (S.EXPLORING, S.APPROACHING, S.FINISHING, S.MANUAL,
                  S.PAUSED):
        sm = _in(state)
        assert sm.finish(), state
        assert sm.state == S.FINISHING and sm.finished
        assert sm.locked and not sm.driving


def test_operator_finish_refused_during_a_crossing():
    for state in (S.ON_STAIRS, S.ON_TERRAIN, S.PUSHING_CURTAIN):
        sm = _in(state)
        assert not sm.finish(), state
        assert sm.state == state and sm.driving


def test_launch_align_after_stopping_in_the_final_cell():
    sm = _in(S.FINISHING)
    assert sm.handle(Event.LAUNCH_ALIGN) is None         # still driving there
    assert sm.mark_finished()
    assert sm.handle(Event.LAUNCH_ALIGN) == S.LAUNCH_ALIGN
    assert not sm.locked and not sm.driving
    assert not sm.finish()                               # already past it
    assert not sm.mark_finished()
    assert sm.handle(Event.START) is None


def test_launch_align_from_manual_and_paused_only():
    for state in (S.MANUAL, S.PAUSED):
        sm = _in(state)
        assert sm.handle(Event.LAUNCH_ALIGN) == S.LAUNCH_ALIGN, state
    for state in (S.EXPLORING, S.APPROACHING, S.ON_STAIRS, S.ON_TERRAIN,
                  S.PUSHING_CURTAIN):
        assert _in(state).handle(Event.LAUNCH_ALIGN) is None, state


def test_launch_align_left_by_manual_or_stop():
    sm = _in(S.PAUSED)
    sm.handle(Event.LAUNCH_ALIGN)
    assert sm.handle(Event.MANUAL) == S.MANUAL and sm.locked
    sm.handle(Event.LAUNCH_ALIGN)
    assert sm.handle(Event.STOP) == S.PAUSED and sm.locked


def test_operator_finish_then_launch_align():
    sm = _in(S.EXPLORING)
    assert sm.finish()
    assert sm.handle(Event.LAUNCH_ALIGN) == S.LAUNCH_ALIGN
