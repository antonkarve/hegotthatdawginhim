"""
Scoring payloads, pre-send validation, responses and delivery (spec 13).

ROS-free. The scoring_client node builds a payload per TaskSubmission,
validates it against competition.yaml, queues it in DeliveryQueue and sends
what the queue says is due; parse_response() turns each HTTP exchange into
an Outcome. Booklet v5.1 pp. 9-13 define the format.
"""

import json
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from lite3_perception.core.competition import Competition, GROUP_ID_RE

PLACEHOLDER_GROUP_ID = 'group00_XXXX'
KEYS = ('group_id', 'task_id', 'task_type', 'scene_type', 'label', 'pos',
        'message')

ACCEPTED = 'accepted'
REJECTED = 'rejected'
FAILING = 'failing'


def is_placeholder(group_id: str) -> bool:
    """Whether group_id is the unregistered placeholder (spec 13.4)."""
    return group_id == PLACEHOLDER_GROUP_ID


@dataclass(frozen=True)
class Submission:
    """One task result, as the reporter sends it."""

    task_id: str
    task_type: str
    scene_type: str = ''
    label: str = ''
    pos: Optional[Tuple[float, float]] = None
    message: str = ''


def build_payload(group_id: str, sub: Submission) -> Dict[str, Any]:
    """Payload in the booklet's key order; pos rounded to 2 decimals."""
    pos = None if sub.pos is None else [round(float(sub.pos[0]), 2),
                                        round(float(sub.pos[1]), 2)]
    return {'group_id': group_id, 'task_id': sub.task_id,
            'task_type': sub.task_type, 'scene_type': sub.scene_type,
            'label': sub.label, 'pos': pos, 'message': sub.message}


def payload_text(payload: Dict[str, Any]) -> str:
    """Return the request body: JSON, keys in payload order."""
    return json.dumps(payload, ensure_ascii=False)


def _is_pos(value: Any) -> bool:
    return (isinstance(value, list) and len(value) == 2
            and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                    and math.isfinite(v) for v in value))


def validate_payload(payload: Dict[str, Any],
                     competition: Competition) -> List[str]:
    """
    Reasons the payload must not be sent; empty if it is valid.

    The evaluated fields of each task type (booklet p. 11) must hold
    vocabulary values; unused strings are "" (p. 10). A qr result may carry
    a scene_type (the p. 12 example does) and pos may be null.
    """
    errors = []
    if list(payload) != list(KEYS):
        return [f'keys must be {list(KEYS)} in that order']
    for key in KEYS:
        if key != 'pos' and not isinstance(payload[key], str):
            errors.append(f'{key} must be a string')
    if errors:
        return errors
    vocab = competition.vocab
    if not GROUP_ID_RE.match(payload['group_id']):
        errors.append(f'group_id {payload["group_id"]!r} is not group##_XXXX')
    elif payload['group_id'] != competition.group_id:
        errors.append('group_id differs from competition.yaml')
    tasks = {t.task_id: t for t in competition.tasks}
    task = tasks.get(payload['task_id'])
    if task is None:
        return errors + [f'unknown task_id {payload["task_id"]!r}']
    kind = payload['task_type']
    if kind != task.task_type:
        return errors + [f'task_type {kind!r} is not {task.task_type!r} for '
                         f'{task.task_id}']
    scene, label, pos = (payload['scene_type'], payload['label'],
                         payload['pos'])
    if kind in ('object', 'hazard', 'survivor'):
        if scene not in vocab.scene_types:
            errors.append(f'scene_type {scene!r} not in scene_types')
        if not _is_pos(pos):
            errors.append('pos must be [x, y]')
        if payload['message'] != '':
            errors.append('message must be "" for this task type')
    if kind == 'object' and label not in vocab.object_labels:
        errors.append(f'label {label!r} not in object_labels')
    if kind == 'hazard' and label not in vocab.hazard_labels:
        errors.append(f'label {label!r} not in hazard_labels')
    if kind in ('survivor', 'qr') and label != '':
        errors.append('label must be "" for this task type')
    if kind == 'qr':
        if not payload['message'].strip():
            errors.append('message must be the decoded QR text')
        if scene != '' and scene not in vocab.scene_types:
            errors.append(f'scene_type {scene!r} not in scene_types')
        if pos is not None and not _is_pos(pos):
            errors.append('pos must be [x, y] or null')
    return errors


@dataclass(frozen=True)
class Outcome:
    """Result of one HTTP exchange."""

    kind: str                  # accepted | rejected | failing
    reason: str = ''
    feedback: str = ''         # practice-mode true/false fields, if any


KNOWN_RESPONSE_KEYS = {'status', 'group_id', 'task_id', 'message', 'reason'}


def practice_feedback(body: Any) -> str:
    """
    Boolean fields of a response other than the known keys, as text.

    The practice server returns true or false per evaluated field (spec
    13.3); the field names are not documented, so any boolean, at any depth,
    is reported as 'name=true'. Never raises.
    """
    found = []

    def walk(value, prefix):
        if isinstance(value, dict):
            for k, v in value.items():
                if not prefix and k in KNOWN_RESPONSE_KEYS:
                    continue
                walk(v, f'{prefix}{k}.' if isinstance(v, dict) else
                     f'{prefix}{k}')
        elif isinstance(value, bool):
            found.append(f'{prefix.rstrip(".")}={str(value).lower()}')

    try:
        walk(body, '')
    except (RecursionError, TypeError):
        return ''
    return ' '.join(found)


def parse_response(status_code: Optional[int], body: Optional[str],
                   error: str = '') -> Outcome:
    """
    Outcome of one exchange (spec 13.3).

    error: transport failure (timeout, connection), with no status. 5xx and
    unparseable bodies are FAILING (retried). A rejected body is REJECTED;
    a 4xx without one is REJECTED with its code.
    """
    if error or status_code is None:
        return Outcome(FAILING, error or 'no response')
    if status_code >= 500:
        return Outcome(FAILING, f'HTTP {status_code}')
    try:
        data = json.loads(body or '')
    except ValueError:
        data = None
    if not isinstance(data, dict):
        if 400 <= status_code < 500:
            return Outcome(REJECTED, f'HTTP {status_code}')
        return Outcome(FAILING, f'unparseable response (HTTP {status_code})')
    feedback = practice_feedback(data)
    status = data.get('status')
    if status == 'rejected':
        reason = data.get('reason') or data.get('message') or ''
        return Outcome(REJECTED, str(reason) or f'HTTP {status_code}',
                       feedback)
    if 400 <= status_code < 500:
        return Outcome(REJECTED, f'HTTP {status_code}', feedback)
    if status == 'accepted' and 200 <= status_code < 300:
        return Outcome(ACCEPTED, str(data.get('message', '')), feedback)
    return Outcome(FAILING, f'unexpected response (HTTP {status_code}, '
                   f'status {status!r})', feedback)


@dataclass
class Entry:
    """A payload waiting to be sent, or in flight."""

    task_id: str
    payload: Dict[str, Any]
    seq: int
    attempts: int = 0
    ready_at: float = 0.0


@dataclass
class Event:
    """A status change for the node to publish."""

    task_id: str
    status: str                # pending | accepted | rejected | failing
    payload: Dict[str, Any]
    attempts: int = 0
    detail: str = ''
    feedback: str = ''


@dataclass
class DeliveryQueue:
    """
    Latest payload per task, sent one at a time, in queue order (13.2).

    Time is passed in, so the rules are tested without a clock. A payload
    that equals the task's accepted one is not sent again. If the payload
    in flight is accepted after a newer one was queued, the newer one is
    still sent; if a newer submission equals the accepted one, nothing is.
    """

    backoff_s: Sequence[float] = (1.0, 2.0, 4.0)
    backoff_max_s: float = 5.0
    _pending: Dict[str, Entry] = field(default_factory=dict)
    _accepted: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    _in_flight: Optional[Entry] = None
    _seq: int = 0

    def submit(self, payload: Dict[str, Any]) -> Event:
        """Queue a payload, replacing the task's queued one."""
        task = payload['task_id']
        if self._accepted.get(task) == payload:
            self._pending.pop(task, None)
            in_flight = self._in_flight
            if in_flight is None or in_flight.task_id != task:
                return Event(task, ACCEPTED, payload,
                             detail='already accepted; not resent')
            # A different payload for this task is in flight; queue this
            # one again so the server ends with it.
        self._seq += 1
        self._pending[task] = Entry(task, payload, self._seq)
        return Event(task, 'pending', payload)

    def next_due(self, now: float) -> Optional[Entry]:
        """Return the entry to send now, marked in flight, or None."""
        if self._in_flight is not None:
            return None
        due = [e for e in self._pending.values() if e.ready_at <= now]
        if not due:
            return None
        entry = min(due, key=lambda e: e.seq)
        del self._pending[entry.task_id]
        entry.attempts += 1
        self._in_flight = entry
        return entry

    def next_ready_at(self) -> Optional[float]:
        """Earliest time an entry becomes due; None if the queue is empty."""
        if not self._pending:
            return None
        return min(e.ready_at for e in self._pending.values())

    def busy(self) -> bool:
        """Whether anything is queued or in flight."""
        return bool(self._pending) or self._in_flight is not None

    def _backoff(self, attempts: int) -> float:
        i = attempts - 1
        if i < len(self.backoff_s):
            delay = self.backoff_s[i]
        else:
            delay = self.backoff_s[-1] * 2 ** (i - len(self.backoff_s) + 1)
        return min(delay, self.backoff_max_s)

    def finish(self, outcome: Outcome, now: float) -> Event:
        """Record the outcome of the entry in flight."""
        entry = self._in_flight
        if entry is None:
            raise RuntimeError('no payload in flight')
        self._in_flight = None
        task = entry.task_id
        superseded = task in self._pending
        if outcome.kind == ACCEPTED:
            self._accepted[task] = entry.payload
            newer = self._pending.get(task)
            if newer is not None and newer.payload == entry.payload:
                del self._pending[task]
        elif outcome.kind == FAILING and not superseded:
            entry.ready_at = now + self._backoff(entry.attempts)
            self._pending[task] = entry
        detail = outcome.reason
        if superseded and outcome.kind == FAILING:
            detail += '; superseded by a newer payload'
        return Event(task, outcome.kind, entry.payload, entry.attempts,
                     detail, outcome.feedback)
