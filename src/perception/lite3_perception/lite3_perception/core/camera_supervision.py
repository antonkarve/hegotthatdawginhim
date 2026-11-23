"""
When to start, stop and restart one side-camera driver (spec section 5).

v4l2_camera does not exit when its device disappears: it logs dequeue
errors and publishes nothing. The supervisor therefore judges a driver by
its camera_info, which v4l2_camera publishes with every frame, and
restarts it when frames stop. A device node that cannot be opened (a dead
container node after a USB re-enumeration) is checked again later instead
of starting a driver that cannot work.
"""

from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Sequence


class State(Enum):
    """Supervision states of one driver."""

    IDLE = 'idle'                 # no driver; start when next_start is due
    STARTING = 'starting'         # driver running, no frame yet
    RUNNING = 'running'           # driver running, frames arriving
    STOPPING = 'stopping'         # stop sent, waiting for the exit


class Action(Enum):
    """What the node must do after a step."""

    NONE = 'none'
    START = 'start'
    STOP = 'stop'                 # SIGINT
    KILL = 'kill'                 # SIGKILL


@dataclass(frozen=True)
class Event:
    """A change worth an alert (error) or a log line (not an error)."""

    text: str
    error: bool


@dataclass
class Step:
    """Result of DriverWatch.step()."""

    action: Action
    events: List[Event]


class DriverWatch:
    """
    State machine for one driver process.

    step() is called periodically with the facts the node can observe:
    whether the device opens, whether the process is alive and when the
    last frame arrived. Failed attempts back off along backoff_s; frames
    reset the backoff.
    """

    def __init__(self, startup_s: float, stale_s: float,
                 kill_timeout_s: float, backoff_s: Sequence[float],
                 device_retry_s: float) -> None:
        """Set the timeouts; the first start is due at once."""
        if not backoff_s:
            raise ValueError('backoff_s must not be empty')
        self.startup_s = startup_s
        self.stale_s = stale_s
        self.kill_timeout_s = kill_timeout_s
        self.backoff_s = list(backoff_s)
        self.device_retry_s = device_retry_s
        self.state = State.IDLE
        self.next_start = float('-inf')
        self.failures = 0
        self.starts = 0
        self._since = 0.0             # start of STARTING or STOPPING
        self._kill_sent = 0.0
        self._device_ok: Optional[bool] = None
        self._ever_ran = False

    @property
    def publishing(self) -> bool:
        """Return True while frames arrive."""
        return self.state is State.RUNNING

    def step(self, now: float, device_ok: bool, alive: bool,
             last_frame: Optional[float], device_error: str = ''
             ) -> Step:
        """Advance the state machine; return the action and events."""
        events: List[Event] = []
        action = Action.NONE
        if self.state is State.IDLE:
            if now >= self.next_start:
                if device_ok:
                    if self._device_ok is False:
                        events.append(Event('device opens again', False))
                    self._device_ok = True
                    self.state = State.STARTING
                    self._since = now
                    self.starts += 1
                    action = Action.START
                else:
                    if self._device_ok is not False:
                        events.append(Event(
                            'device cannot be opened'
                            + (f' ({device_error})' if device_error else '')
                            + f'; checking every {self.device_retry_s:g} s',
                            True))
                    self._device_ok = False
                    self.next_start = now + self.device_retry_s
        elif self.state in (State.STARTING, State.RUNNING):
            fresh = last_frame is not None and last_frame >= self._since
            if not alive:
                events.append(Event(
                    f'driver exited; restart in {self._backoff():g} s', True))
                self._fail(now)
            elif self.state is State.STARTING and fresh:
                self.state = State.RUNNING
                self.failures = 0
                events.append(Event(
                    'driver publishing again' if self._ever_ran
                    else 'driver publishing', False))
                self._ever_ran = True
            elif self.state is State.STARTING and \
                    now - self._since > self.startup_s:
                events.append(Event(
                    f'no frames {self.startup_s:g} s after start; '
                    'restarting the driver', True))
                action = self._stop(now)
            elif self.state is State.RUNNING and \
                    now - last_frame > self.stale_s:
                events.append(Event(
                    f'no frames for {self.stale_s:g} s; restarting the '
                    'driver', True))
                action = self._stop(now)
        elif self.state is State.STOPPING:
            if not alive:
                self._fail(now)
            elif now - self._kill_sent > self.kill_timeout_s:
                self._kill_sent = now
                action = Action.KILL
        return Step(action, events)

    def _backoff(self) -> float:
        return self.backoff_s[min(self.failures, len(self.backoff_s) - 1)]

    def _stop(self, now: float) -> Action:
        self.state = State.STOPPING
        self._since = now
        self._kill_sent = now
        return Action.STOP

    def _fail(self, now: float) -> None:
        self.next_start = now + self._backoff()
        self.failures += 1
        self.state = State.IDLE
