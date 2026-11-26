"""
Mission control state machine (SPEC_MISSION_NAV.md 2.5).

ROS-free. States in use: PAUSED, EXPLORING, APPROACHING (P3); FINISHING,
ON_STAIRS and MANUAL (2026-11-23, booklet v6.3); ON_TERRAIN and
PUSHING_CURTAIN (P5, 2026-11-25).

- FINISHING: driving to the final cell; once there (finished) the lock is
  set and the state stays FINISHING ("heading to or in the final cell").
- ON_STAIRS: the stairs behaviour drives; Nav2 has no goal.
- ON_TERRAIN, PUSHING_CURTAIN: the terrain or curtain behaviour drives;
  Nav2 has no goal.
- MANUAL: a declared manual intervention. The lock is set and the
  locomotion manager stops its output, so the remote can drive. START from
  MANUAL goes straight back to exploring.
- LAUNCH_ALIGN (2026-11-26): stopped in the final cell, launch_seq turns
  the robot (SPEC 7.3). Entered once FINISHING is finished, or from MANUAL
  or PAUSED (operator command). Nothing drives and the lock is off; STOP
  and MANUAL leave it.
- finish(): the operator ends the run where the robot stands (rule 3),
  FINISHING with finished set, from any state but a crossing.
"""

from enum import Enum
from typing import Dict, Optional, Tuple

from lite3_mission.core.states import ContractState as S


class Event(Enum):
    """Inputs that change the mission state."""

    START = 'start'                     # start service called
    STOP = 'stop'                       # stop service, marshal stop
    DETOUR_ACCEPTED = 'detour_accepted'
    DETOUR_ENDED = 'detour_ended'       # reached, expired, cancelled, failed
    EXPLORATION_DONE = 'exploration_done'
    FAULT = 'fault'                     # e.g. Nav2 unavailable
    FINAL_GOAL = 'final_goal'           # only the final cell is left
    FINAL_FAILED = 'final_failed'       # the goal in the final cell failed
    STAIRS_START = 'stairs_start'       # lined up; the crossing begins
    STAIRS_DONE = 'stairs_done'         # crossed
    MANUAL = 'manual'                   # manual service: operator takes over
    TERRAIN_START = 'terrain_start'     # lined up; the terrain crossing begins
    TERRAIN_DONE = 'terrain_done'       # crossed, or given up before the gait
    CURTAIN_START = 'curtain_start'     # lined up; the push begins
    CURTAIN_DONE = 'curtain_done'       # pushed through, or given up
    LAUNCH_ALIGN = 'launch_align'       # stopped in the final cell: hand over


_TABLE: Dict[Tuple[S, Event], S] = {
    (S.PAUSED, Event.START): S.EXPLORING,
    (S.MANUAL, Event.START): S.EXPLORING,
    (S.EXPLORING, Event.DETOUR_ACCEPTED): S.APPROACHING,
    (S.APPROACHING, Event.DETOUR_ENDED): S.EXPLORING,
    (S.EXPLORING, Event.EXPLORATION_DONE): S.PAUSED,
    (S.APPROACHING, Event.EXPLORATION_DONE): S.PAUSED,
    (S.EXPLORING, Event.FINAL_GOAL): S.FINISHING,
    (S.FINISHING, Event.FINAL_FAILED): S.EXPLORING,
    (S.EXPLORING, Event.STAIRS_START): S.ON_STAIRS,
    (S.ON_STAIRS, Event.STAIRS_DONE): S.EXPLORING,
    (S.EXPLORING, Event.TERRAIN_START): S.ON_TERRAIN,
    (S.ON_TERRAIN, Event.TERRAIN_DONE): S.EXPLORING,
    (S.EXPLORING, Event.CURTAIN_START): S.PUSHING_CURTAIN,
    (S.PUSHING_CURTAIN, Event.CURTAIN_DONE): S.EXPLORING,
    (S.MANUAL, Event.LAUNCH_ALIGN): S.LAUNCH_ALIGN,
    (S.PAUSED, Event.LAUNCH_ALIGN): S.LAUNCH_ALIGN,
}

# States the operator may end the run from: not halfway through a crossing.
_FINISH_FROM = (S.EXPLORING, S.APPROACHING, S.FINISHING, S.MANUAL, S.PAUSED)


class MissionStateMachine:
    """Holds the contract state and applies events."""

    def __init__(self) -> None:
        self.state = S.PAUSED
        self.finished = False           # in the final cell

    def handle(self, event: Event) -> Optional[S]:
        """Apply an event; return the new state if it changed, else None."""
        if event in (Event.STOP, Event.FAULT):
            new = S.PAUSED
        elif event == Event.MANUAL:
            new = S.MANUAL
        elif event == Event.LAUNCH_ALIGN and self.state == S.FINISHING:
            new = S.LAUNCH_ALIGN if self.finished else None
        else:
            new = _TABLE.get((self.state, event))
        if new is None or new == self.state:
            return None
        self.state = new
        self.finished = False
        return new

    def mark_finished(self) -> bool:
        """Record arrival in the final cell; False unless FINISHING."""
        if self.state != S.FINISHING:
            return False
        self.finished = True
        return True

    def finish(self) -> bool:
        """End the run where the robot stands; False if not allowed now."""
        if self.state not in _FINISH_FROM:
            return False
        self.state, self.finished = S.FINISHING, True
        return True

    @property
    def locked(self) -> bool:
        """Return whether the twist_mux pause lock must be set."""
        return self.state in (S.PAUSED, S.UNKNOWN, S.MANUAL) or \
            (self.state == S.FINISHING and self.finished)

    @property
    def driving(self) -> bool:
        """Return whether mission control should keep a goal active."""
        return self.state in (S.EXPLORING, S.APPROACHING, S.ON_STAIRS,
                              S.ON_TERRAIN, S.PUSHING_CURTAIN) or \
            (self.state == S.FINISHING and not self.finished)
