"""
The dashboard's view of the run, fed by the ROS bridge with plain values.

Thread-safe: the bridge writes from the executor thread, the UI reads from the
Qt thread.
"""

from collections import deque
from dataclasses import dataclass, field, replace
import threading
from typing import Deque, Dict, List, Optional

# lite3_interfaces/Report status values (docs/SPEC.md 7.2).
REPORT_STATUS = {0: 'NONE', 1: 'PENDING', 2: 'ACCEPTED', 3: 'REJECTED',
                 4: 'FAILING', 5: 'INVALID', 6: 'DRY_RUN'}
# lite3_interfaces/LaunchStatus status values.
LAUNCH_STATUS = {0: 'IDLE', 1: 'SEARCHING', 2: 'ALIGNING', 3: 'ALIGNED', 4: 'FAILED'}
# rcl_interfaces/Log levels.
LOG_LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}


@dataclass
class TaskRow:
    """One task of the Tasks tab: the latest Report, plus delivery detail."""

    task_id: str
    task_type: str = ''
    scene_type: str = ''
    label: str = ''
    cell: Optional[tuple] = None
    message: str = ''
    score: float = 0.0
    status: int = 0
    detail: str = ''
    changed_at: float = 0.0
    attempts: Optional[int] = None
    payload: str = ''

    @property
    def status_name(self) -> str:
        """Return the status as a word."""
        return REPORT_STATUS.get(self.status, str(self.status))


@dataclass
class LaunchInfo:
    """Latest /launch_seq/status."""

    status: int = 0
    error_px: float = float('nan')
    confidence: float = 0.0
    reason: str = ''
    received_at: float = 0.0

    @property
    def status_name(self) -> str:
        """Return the status as a word."""
        return LAUNCH_STATUS.get(self.status, str(self.status))


@dataclass
class Alert:
    """One line of the Alerts tab."""

    received_at: float
    source: str
    level: str
    text: str


@dataclass
class ModelSnapshot:
    """A consistent copy of the model for one UI refresh."""

    mission_state: Optional[int] = None
    mission_state_at: float = 0.0
    mission_start: Optional[float] = None
    launch: Optional[LaunchInfo] = None
    tasks: List[TaskRow] = field(default_factory=list)
    alerts: List[Alert] = field(default_factory=list)
    last_message_at: float = 0.0
    messages: int = 0
    reporting: Optional[str] = None     # /perception/reporting


class RunModel:
    """Latest value per topic, task rows and the alert list."""

    def __init__(self, alerts_max: int = 300) -> None:
        """Create an empty model keeping at most alerts_max alerts."""
        self._lock = threading.Lock()
        self._state: Optional[int] = None
        self._state_at = 0.0
        self._start: Optional[float] = None
        self._launch: Optional[LaunchInfo] = None
        self._tasks: Dict[str, TaskRow] = {}
        self._alerts: Deque[Alert] = deque(maxlen=alerts_max)
        self._last = 0.0
        self._count = 0
        self._reporting: Optional[str] = None

    def _touch(self, now: float) -> None:
        self._last = max(self._last, now)
        self._count += 1

    def on_activity(self, now: float) -> None:
        """Count a message stored elsewhere (the arena state) for the ROS age field."""
        with self._lock:
            self._touch(now)

    def on_mission_state(self, state: int, now: float) -> None:
        """Store /mission/state."""
        with self._lock:
            self._state, self._state_at = int(state), now
            self._touch(now)

    def on_mission_start(self, stamp_s: float, now: float) -> None:
        """Store the /mission/start stamp (seconds)."""
        with self._lock:
            self._start = stamp_s
            self._touch(now)

    def on_launch_status(self, info: LaunchInfo, now: float) -> None:
        """Store /launch_seq/status."""
        with self._lock:
            self._launch = replace(info, received_at=now)
            self._touch(now)

    def on_report(self, task_id: str, now: float, **fields) -> None:
        """Store one /reports message; a newer one for the task replaces it."""
        with self._lock:
            row = self._tasks.get(task_id) or TaskRow(task_id=task_id)
            before = (row.status, row.scene_type, row.label, row.cell, row.message)
            for k, v in fields.items():
                setattr(row, k, v)
            if (row.status, row.scene_type, row.label, row.cell, row.message) != before \
                    or not row.changed_at:
                row.changed_at = now
            self._tasks[task_id] = row
            self._touch(now)

    def on_task_status(self, task_id: str, attempts: int, payload: str, now: float) -> None:
        """Store delivery detail from /perception/task_status."""
        with self._lock:
            row = self._tasks.get(task_id) or TaskRow(task_id=task_id)
            row.attempts, row.payload = int(attempts), payload
            self._tasks[task_id] = row
            self._touch(now)

    def on_reporting(self, status: str, now: float) -> None:
        """Store perception's reporting switch (/perception/reporting)."""
        with self._lock:
            self._reporting = status
            self._touch(now)

    def clear_run(self) -> None:
        """Forget the last run's tasks, start time and reporting state (a reset)."""
        with self._lock:
            self._tasks.clear()
            self._start = None
            self._reporting = None

    def on_alert(self, source: str, level: str, text: str, now: float) -> None:
        """Add one alert line."""
        with self._lock:
            self._alerts.append(Alert(now, source, level, text))
            self._touch(now)

    def snapshot(self) -> ModelSnapshot:
        """Return a consistent copy for the UI."""
        with self._lock:
            return ModelSnapshot(
                mission_state=self._state, mission_state_at=self._state_at,
                mission_start=self._start,
                launch=replace(self._launch) if self._launch else None,
                tasks=[replace(self._tasks[k]) for k in sorted(self._tasks)],
                alerts=list(self._alerts), last_message_at=self._last,
                messages=self._count, reporting=self._reporting)


def format_age(seconds: Optional[float]) -> str:
    """Return a short age such as 3s, 2m05s or '-'."""
    if seconds is None or seconds != seconds or seconds < 0:
        return '-'
    s = int(seconds)
    if s < 60:
        return f'{s}s'
    if s < 3600:
        return f'{s // 60}m{s % 60:02d}s'
    return f'{s // 3600}h{(s % 3600) // 60:02d}m'


def run_clock(start_s: Optional[float], now: float, length_s: float) -> str:
    """Return the run time as mm:ss and the time left, or '' before the start."""
    if start_s is None:
        return ''
    t = max(0.0, now - start_s)
    left = length_s - t
    sign = '' if left >= 0 else '+'
    return f'{int(t) // 60:02d}:{int(t) % 60:02d} ({sign}{format_age(abs(left))} ' \
           f'{"left" if left >= 0 else "over"})'
