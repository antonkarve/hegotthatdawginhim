"""P4 G5: AI-state codes and the stairs cell rule (core/gait.py plan_gait)."""

from lite3_locomotion.core.gait import (
    AI_BASIC, AI_ENTER, AI_EXIT, allowed, allow_list_for, DENIED_CODES,
    ERR_CELL_RULE, ERR_NO_POSE, ERR_UNKNOWN_GAIT, GAIT_NORMAL, GAIT_STAIRS,
    GAIT_TERRAIN, plan_gait, stairs_allowed)
import pytest

REG_LOW, RUG_GENERAL = 0x21010300, 0x21010401
STAIRS = [(0, 2)]


def plan(gait, in_ai=False, cell=(0, 1), lab=False):
    return plan_gait(gait, in_ai, REG_LOW, RUG_GENERAL, lab, cell, STAIRS)


@pytest.mark.parametrize('cell', [(0, 2), (0, 1), (1, 2), (-1, 2), (0, 3)])
def test_stairs_allowed_in_stairs_cell_and_neighbours(cell):
    assert stairs_allowed(cell, STAIRS) == ''


@pytest.mark.parametrize('cell', [(1, 1), (0, 0), (2, 2), (1, 3)])
def test_stairs_refused_elsewhere(cell):
    assert stairs_allowed(cell, STAIRS) == ERR_CELL_RULE


def test_stairs_needs_a_pose():
    assert plan(GAIT_STAIRS, cell=None) == ([], ERR_NO_POSE, False)


def test_stairs_enters_ai_then_basic_gait():
    assert plan(GAIT_STAIRS) == ([AI_ENTER, AI_BASIC], '', True)


def test_stairs_refused_outside_cell_rule_sends_nothing():
    assert plan(GAIT_STAIRS, cell=(1, 0)) == ([], ERR_CELL_RULE, False)


def test_stairs_when_already_in_ai_sends_nothing():
    assert plan(GAIT_STAIRS, in_ai=True) == ([], '', True)


@pytest.mark.parametrize('gait, code', [(GAIT_NORMAL, REG_LOW),
                                        (GAIT_TERRAIN, RUG_GENERAL)])
def test_normal_from_ai_exits_ai_first(gait, code):
    codes, err, in_ai = plan(gait, in_ai=True, cell=(1, 1))
    assert codes == [AI_EXIT, code] and err == '' and in_ai is False


def test_normal_outside_ai_is_one_code():
    assert plan(GAIT_NORMAL, cell=(5, 5)) == ([REG_LOW], '', False)


def test_exit_allowed_anywhere():
    """Leaving AI is never blocked by the cell rule."""
    codes, err, _ = plan(GAIT_NORMAL, in_ai=True, cell=(9, 9))
    assert err == '' and codes[0] == AI_EXIT


def test_lab_ai_gait_unchanged():
    assert plan(GAIT_NORMAL, lab=True) == ([AI_ENTER, AI_BASIC], '', True)
    assert plan(GAIT_TERRAIN, in_ai=True, lab=True) == ([], '', True)


def test_unknown_gait():
    assert plan(7) == ([], ERR_UNKNOWN_GAIT, False)


def test_ai_codes_pass_the_allow_list_only_with_stairs_enabled():
    base = [REG_LOW, RUG_GENERAL]
    for code in (AI_ENTER, AI_BASIC, AI_EXIT):
        assert not allowed(code, allow_list_for(base, False))
        assert allowed(code, allow_list_for(base, True))
    for code in DENIED_CODES:
        assert not allowed(code, allow_list_for(base, True))
