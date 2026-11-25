"""Tests for the AI state kept across restarts (core/gait.py)."""

from lite3_locomotion.core.gait import (
    AI_BASIC, AI_ENTER, AI_EXIT, GAIT_NORMAL, GAIT_STAIRS, plan_gait,
    read_ai_state, write_ai_state)

NORMAL, TERRAIN = 0x21010300, 0x21010407


def test_no_file_means_not_in_ai(tmp_path):
    assert read_ai_state('') is False
    assert read_ai_state(str(tmp_path / 'missing')) is False


def test_round_trip(tmp_path):
    path = str(tmp_path / 'ai_state')
    assert write_ai_state(path, True)
    assert read_ai_state(path) is True
    assert write_ai_state(path, False)
    assert read_ai_state(path) is False


def test_garbage_or_unreadable_means_not_in_ai(tmp_path):
    path = tmp_path / 'ai_state'
    path.write_bytes(b'\xff\xfe maybe')
    assert read_ai_state(str(path)) is False
    assert read_ai_state(str(tmp_path)) is False        # a directory


def test_empty_path_writes_nothing_and_succeeds():
    assert write_ai_state('', True) is True


def test_unwritable_path_reports_failure(tmp_path):
    assert write_ai_state(str(tmp_path / 'no_dir' / 'ai_state'), True) is False


def test_restart_after_an_abort_in_ai_sends_exit_ai_first(tmp_path):
    # First run: the stairs gait in the cell before the stairs, then abort.
    path = str(tmp_path / 'ai_state')
    codes, err, in_ai = plan_gait(GAIT_STAIRS, read_ai_state(path), NORMAL,
                                  TERRAIN, False, (0, 1), [(0, 2)])
    assert (codes, err, in_ai) == ([AI_ENTER, AI_BASIC], '', True)
    write_ai_state(path, in_ai)
    # Second run (a new process): the start gait, anywhere in the arena.
    codes, err, in_ai = plan_gait(GAIT_NORMAL, read_ai_state(path), NORMAL,
                                  TERRAIN, False, (0, 0), [])
    assert (codes, err, in_ai) == ([AI_EXIT, NORMAL], '', False)
