"""
When the reporter may collect evidence (SPEC_PERCEPTION.md section 10.10).

Nothing is collected before the run starts (GO: the mission start message,
or a fallback mission state), so detections of the operators setting the
robot up never become survivors or scenes. The operator can turn reporting
off and on at any time, for example while carrying the robot to a cell by
hand. Evidence counts only if it was captured while reporting was on and it
is still on when it arrives, so frames from before a resume that arrive
late are dropped too.
"""

from dataclasses import dataclass
from typing import Optional

WAITING = 'waiting for GO'
ON = 'on'
OFF = 'off (operator)'


@dataclass
class GateChange:
    """A change of the gate: whether it is open now, and why."""

    open: bool
    status: str
    reason: str


class ReportingGate:
    """
    The reporting switch: closed until the run starts, then operator-set.

    The operator's choice is None (automatic: open once started), True
    (open, also before GO, for a run driven by hand) or False (closed).
    """

    def __init__(self, before_start: bool = False) -> None:
        """Create a gate; before_start opens it at once (bag replays)."""
        self._started_at: Optional[float] = None
        self._operator: Optional[bool] = None
        self._before_start = before_start
        self._open_since: Optional[float] = None
        self._first_open: Optional[float] = None
        if before_start:
            self._open_since = float('-inf')

    @property
    def open(self) -> bool:
        """Return True if evidence is collected now."""
        return self._open_since is not None

    @property
    def started(self) -> bool:
        """Return True once the run is under way: GO, or its fallback."""
        return self._started_at is not None

    @property
    def first_open(self) -> Optional[float]:
        """Return when the gate first opened in this run, or None."""
        return self._first_open

    def status(self) -> str:
        """Return the status text: waiting for GO, on, or off (operator)."""
        if self.open:
            return ON
        if self._operator is False:
            return OFF
        return WAITING

    def allows(self, stamp: float) -> bool:
        """Return True if evidence captured at stamp counts now."""
        return self._open_since is not None and stamp >= self._open_since

    def _want(self) -> bool:
        if self._operator is not None:
            return self._operator
        return self._before_start or self.started

    def _apply(self, now: float, reason: str) -> Optional[GateChange]:
        want = self._want()
        if want == self.open:
            return None
        if want:
            self._open_since = now
            if self._first_open is None:
                self._first_open = now
        else:
            self._open_since = None
        return GateChange(want, self.status(), reason)

    def on_start(self, now: float, reason: str = 'GO') -> Optional[GateChange]:
        """
        Note the run's start; returns the change, if any.

        An operator OFF set before the start is cleared: GO means report,
        and a switch left off by habit before GO would lose the whole run.
        An OFF set after the start stays (a second GO after a carry does
        not resume reporting by itself).
        """
        if self.started:
            return None
        self._started_at = now
        if self._operator is False:
            self._operator = None
            reason += '; the operator OFF set before GO was cleared'
        return self._apply(now, reason)

    def set_operator(self, on: bool, now: float) -> Optional[GateChange]:
        """Turn reporting on or off on the operator's request."""
        self._operator = bool(on)
        return self._apply(now, 'operator ' + ('ON' if on else 'OFF'))
