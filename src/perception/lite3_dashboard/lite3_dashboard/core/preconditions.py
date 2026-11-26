"""
Precondition checks for the command buttons (plan 3.3 and section 10).

Since 2026-11-26 (Anton) nothing here stops a command: every button runs on
one click. A failed precondition marks the button and is noted in the
console when the button is pressed.
"""

from dataclasses import dataclass, field
from typing import List, Optional

from .commands import Command

# lite3_interfaces/MissionState values (docs/SPEC.md 7.2).
STATE_UNKNOWN = 0
STATE_FINISHING = 6
STATE_PAUSED = 7
STATE_MANUAL = 8
STATE_NAMES = {
    0: 'UNKNOWN', 1: 'EXPLORING', 2: 'APPROACHING', 3: 'ON_STAIRS',
    4: 'ON_TERRAIN', 5: 'PUSHING_CURTAIN', 6: 'FINISHING', 7: 'PAUSED',
    8: 'MANUAL', 9: 'LAUNCH_ALIGN',
}


@dataclass
class Snapshot:
    """What the dashboard knows when a button is about to be pressed."""

    link_ok: bool = False
    nav_running: Optional[bool] = None
    nav_since_boot: Optional[bool] = None
    rec_running: Optional[bool] = None
    mission_state: Optional[int] = None
    mission_started: bool = False
    auto_requested: bool = False
    launch_seen: bool = False          # anything on /launch_seq/status

    @property
    def run_in_progress(self) -> bool:
        """Return True from /mission/start while the robot runs on its own."""
        return (self.mission_started and self.mission_state is not None
                and self.mission_state not in (STATE_UNKNOWN, STATE_PAUSED, STATE_MANUAL))


@dataclass
class Decision:
    """Outcome for one command: blockers mark the button; warnings are notes."""

    blockers: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)

    @property
    def allowed(self) -> bool:
        """Return True if every precondition holds."""
        return not self.blockers


def _check(name: str, s: Snapshot) -> Optional[str]:
    """Return why the named precondition fails, or None if it holds."""
    if name == 'nav_since_boot':
        if s.nav_since_boot is not True:
            return ('our stack has not started since the robot booted: a lab alias '
                    'or pub line first would set the bridge QoS wrong (power-cycle '
                    'needed then)')
    elif name == 'nav_running':
        if s.nav_running is not True:
            return 'navigation stack not running (rr up)'
    elif name == 'link_ok':
        if not s.link_ok:
            return 'link to the NUC is down'
    elif name == 'state_startable':
        if s.mission_state not in (None, STATE_UNKNOWN, STATE_PAUSED):
            return f'mission state is {STATE_NAMES.get(s.mission_state, s.mission_state)}'
    elif name == 'rec_running':
        if s.rec_running is not True:
            return 'not recording (rr rec <name>)'
    elif name == 'auto_requested':
        if not s.auto_requested:
            return 'auto mode not requested from this dashboard'
    elif name == 'state_launch_alignable':
        # docs/SPEC.md 7.3: from FINISHING once stopped in the final cell,
        # MANUAL or PAUSED; mission_nav refuses the others.
        if s.mission_state not in (STATE_FINISHING, STATE_PAUSED, STATE_MANUAL):
            name_ = STATE_NAMES.get(s.mission_state, s.mission_state)
            return (f'mission state is {name_}: launch alignment needs FINISHING '
                    '(stopped in the final cell), MANUAL or PAUSED')
    elif name == 'launch_seq_seen':
        if not s.launch_seen:
            return 'nothing from launch_seq (/launch_seq/status): is it running?'
    else:
        return f'unknown precondition {name}'
    return None


def decide(cmd: Command, s: Snapshot) -> Decision:
    """Evaluate a command's preconditions against the snapshot."""
    d = Decision()
    if cmd.tier == 'stop':
        return d
    if s.run_in_progress and cmd.tier != 'read' and not cmd.allowed_in_run:
        d.blockers.append('run in progress: only Stop, manual takeover and read '
                          'commands (competition rule)')
    for name in cmd.requires:
        why = _check(name, s)
        if why:
            d.blockers.append(why)
    for name in cmd.warns:
        why = _check(name, s)
        if why:
            d.warnings.append(why)
    if cmd.note:
        d.warnings.append(cmd.note)
    return d
