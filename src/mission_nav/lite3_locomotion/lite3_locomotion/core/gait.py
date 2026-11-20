"""
Gait requests and the motion-host code allow-list (spec 2.3 C6, 5.8).

Plan P2 decisions P2-D7 and P2-D10. Codes come from DEEP Robotics' motion
host UDP manual, section 1.2. ROS-free.
"""

from typing import Iterable, List, Optional, Tuple

# Gait request values; mirror lite3_mission_nav_interfaces/srv/SetGait.
GAIT_NORMAL = 0
GAIT_STAIRS = 1
GAIT_TERRAIN = 2

# Never sent, whatever the configured allow-list says (organiser ban on
# stunts, 2026-11-17; spec C6). Fixed here so a config edit cannot allow them.
DENIED_CODES = frozenset({
    0x21010202,  # stand/sit toggle
    0x21010C05,  # reset to zero (joint initialisation)
    0x21010C01,  # save data: zeroes motor torque, stops the motion program
    0x21010C0A,  # voice commands (drive the robot and trigger actions)
    0x21010204,  # twist body
    0x21010205,  # roll over
    0x2101030C,  # moonwalk
    0x21010502,  # backflip
    0x21010507,  # greet
    0x2101050B,  # jump forward
    0x2101020D,  # twist jump
    0x21010529,  # AI jump gait
    0x2101052C,  # AI stand gait
    0x2101052E,  # AI extreme-speed gait
    0x2101030E,  # AI actions (handstand, flip, jump)
})

# AI state codes (spec 2.7). Allowed only with the lab-only switch
# lab_ai_gait (owner, 2026-11-20); the organiser rule allows the AI gait in
# competition only from the cell before to the cell after the stairs (P4).
AI_ENTER = 0x21010528        # enter AI state
AI_BASIC = 0x2101052A        # AI basic (walking) gait
AI_EXIT = 0x2101052B         # exit AI state
LAB_AI_CODES = (AI_ENTER, AI_BASIC, AI_EXIT)

ERR_NONE = ''
ERR_NOT_SUPPORTED = 'not_supported'
ERR_UNKNOWN_GAIT = 'unknown_gait'


def allowed(code: int, allow_list: Iterable[int]) -> bool:
    """Return True if code may be sent: on the allow-list and not denied."""
    return code not in DENIED_CODES and code in set(allow_list)


def allow_list_for(allow_list: Iterable[int],
                   lab_ai_gait: bool) -> List[int]:
    """Return the allow-list, plus the AI enter/basic/exit codes if lab."""
    codes = list(allow_list)
    if lab_ai_gait:
        codes += [c for c in LAB_AI_CODES if c not in codes]
    return codes


def gait_codes(gait: int, normal_code: int, terrain_code: int,
               lab_ai_gait: bool) -> Tuple[List[int], str]:
    """
    Map a gait request to the codes to send, in order.

    With lab_ai_gait, NORMAL and TERRAIN both enter the AI state and select
    the AI basic gait (the gait the owner reports stable on all terrain).
    """
    if lab_ai_gait and gait in (GAIT_NORMAL, GAIT_TERRAIN):
        return [AI_ENTER, AI_BASIC], ERR_NONE
    code, error = gait_code(gait, normal_code, terrain_code)
    return ([code] if code is not None else []), error


def gait_code(gait: int, normal_code: int,
              terrain_code: int) -> Tuple[Optional[int], str]:
    """
    Map a gait request to the motion-host code to send.

    Returns (code, '') on success, or (None, error). GAIT_STAIRS needs the
    AI state and the stairs cell rule, which arrive in P4.
    """
    if gait == GAIT_NORMAL:
        return normal_code, ERR_NONE
    if gait == GAIT_TERRAIN:
        return terrain_code, ERR_NONE
    if gait == GAIT_STAIRS:
        return None, ERR_NOT_SUPPORTED
    return None, ERR_UNKNOWN_GAIT
