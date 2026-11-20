"""
Mission control state machine for P3 (SPEC_MISSION_NAV.md 2.5).

ROS-free. P3 covers PAUSED, EXPLORING and APPROACHING. Exploration complete
returns to PAUSED with the lock set; P6 replaces that with FINISHING.
Stairs, curtain, terrain and manual states come in P4-P6.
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


_TABLE: Dict[Tuple[S, Event], S] = {
    (S.PAUSED, Event.START): S.EXPLORING,
    (S.EXPLORING, Event.DETOUR_ACCEPTED): S.APPROACHING,
    (S.APPROACHING, Event.DETOUR_ENDED): S.EXPLORING,
    (S.EXPLORING, Event.EXPLORATION_DONE): S.PAUSED,
    (S.APPROACHING, Event.EXPLORATION_DONE): S.PAUSED,
}

# The pause lock is set in every state where no velocity source may drive.
LOCKED_STATES = {S.PAUSED, S.UNKNOWN}


class MissionStateMachine:
    """Holds the contract state and applies events."""

    def __init__(self) -> None:
        self.state = S.PAUSED

    def handle(self, event: Event) -> Optional[S]:
        """Apply an event; return the new state if it changed, else None."""
        if event in (Event.STOP, Event.FAULT):
            new = S.PAUSED
        else:
            new = _TABLE.get((self.state, event))
        if new is None or new == self.state:
            return None
        self.state = new
        return new

    @property
    def locked(self) -> bool:
        """Return whether the twist_mux pause lock must be set."""
        return self.state in LOCKED_STATES

    @property
    def driving(self) -> bool:
        """Return whether mission control should keep a Nav2 goal active."""
        return self.state in (S.EXPLORING, S.APPROACHING)
