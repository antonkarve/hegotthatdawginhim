"""P2 gate G9: gait requests and the C6 allow-list (core/gait.py)."""

import pytest

from lite3_locomotion.core.gait import (
    allow_list_for, allowed, DENIED_CODES, ERR_NOT_SUPPORTED,
    ERR_UNKNOWN_GAIT, GAIT_NORMAL, GAIT_STAIRS, GAIT_TERRAIN, gait_code,
    gait_codes, LAB_AI_CODES)

REG_LOW = 0x21010300
RUG_GENERAL = 0x21010401
MOVING_MODE = 0x21010D06
SOFT_STOP = 0x21020C0E
P2_ALLOW = [0x21010300, 0x21010307, 0x21010303,
            0x21010401, 0x21010402, 0x21010407,
            MOVING_MODE, SOFT_STOP, 0x21010C0E, 0x21040001]
AI_ENTER, AI_EXIT, AI_BASIC = 0x21010528, 0x2101052B, 0x2101052A


def test_normal_and_terrain_give_configured_codes():
    assert gait_code(GAIT_NORMAL, REG_LOW, RUG_GENERAL) == (REG_LOW, '')
    assert gait_code(GAIT_TERRAIN, REG_LOW, RUG_GENERAL) == (RUG_GENERAL, '')


def test_stairs_not_supported_in_p2():
    assert gait_code(GAIT_STAIRS, REG_LOW, RUG_GENERAL) == \
        (None, ERR_NOT_SUPPORTED)


def test_unknown_gait_refused():
    assert gait_code(7, REG_LOW, RUG_GENERAL) == (None, ERR_UNKNOWN_GAIT)


@pytest.mark.parametrize('code', P2_ALLOW)
def test_p2_codes_allowed(code):
    assert allowed(code, P2_ALLOW)


@pytest.mark.parametrize('code', sorted(DENIED_CODES))
def test_denied_codes_refused_even_if_allow_listed(code):
    assert not allowed(code, P2_ALLOW + [code])


@pytest.mark.parametrize('code', [AI_ENTER, AI_EXIT, AI_BASIC])
def test_ai_codes_refused_in_p2(code):
    assert not allowed(code, P2_ALLOW)


def test_unknown_code_refused():
    assert not allowed(0x21010C06, P2_ALLOW)   # continuous motion: not listed
    assert not allowed(0, P2_ALLOW)


def test_deny_list_covers_every_stunt_and_ai_mode_code():
    stunts = {0x21010204, 0x21010205, 0x2101030C, 0x21010502, 0x21010507,
              0x2101050B, 0x2101020D, 0x21010529, 0x2101052C, 0x2101052E,
              0x2101030E}
    assert stunts <= DENIED_CODES


# Lab-only AI gait switch (owner, 2026-11-20).

def test_lab_ai_off_keeps_ai_codes_refused():
    allow = allow_list_for(P2_ALLOW, lab_ai_gait=False)
    for code in (AI_ENTER, AI_EXIT, AI_BASIC):
        assert not allowed(code, allow)
    assert gait_codes(GAIT_NORMAL, REG_LOW, RUG_GENERAL, False) == \
        ([REG_LOW], '')


def test_lab_ai_on_allows_only_enter_basic_exit():
    allow = allow_list_for(P2_ALLOW, lab_ai_gait=True)
    assert set(LAB_AI_CODES) == {AI_ENTER, AI_BASIC, AI_EXIT}
    for code in LAB_AI_CODES:
        assert allowed(code, allow)
    for code in (0x21010529, 0x2101052C, 0x2101052E, 0x2101030E):
        assert not allowed(code, allow)          # AI jump/stand/speed/actions


def test_lab_ai_on_maps_normal_and_terrain_to_ai_basic():
    for gait in (GAIT_NORMAL, GAIT_TERRAIN):
        assert gait_codes(gait, REG_LOW, RUG_GENERAL, True) == \
            ([AI_ENTER, AI_BASIC], '')
    assert gait_codes(GAIT_STAIRS, REG_LOW, RUG_GENERAL, True) == \
        ([], ERR_NOT_SUPPORTED)
