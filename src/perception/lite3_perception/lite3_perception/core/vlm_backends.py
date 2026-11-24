"""
VLM backends: course server and Gemini, circuit breaker, worker (spec 12).

ROS-free (uses requests). Each backend turns (JPEG, prompt) into a
RawReply; BackendWorker runs one backend on its own thread with its own
queue (oldest dropped), one request in flight, timeout and retries, and a
CircuitBreaker. ReplayBackend answers from recorded replies for bag tests.
The cloud API key is read from the environment and never logged.
"""

import base64
import json
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Deque, Dict, List, Optional, Sequence

import requests

from lite3_perception.core.competition import Vocab

GEMINI_URL = ('https://generativelanguage.googleapis.com/v1beta/models/'
              '{model}:generateContent')


@dataclass
class RawReply:
    """One backend call's outcome, before validation."""

    ok: bool
    text: str = ''                    # the model's answer (JSON text)
    error: str = ''
    latency_s: float = 0.0
    usage: Dict[str, int] = field(default_factory=dict)
    retry_after_s: Optional[float] = None


def build_prompt(template: str, vocab: Vocab) -> str:
    """Insert the vocabularies from competition.yaml into the template."""
    return template.format(
        scene_types=', '.join(vocab.scene_types),
        object_labels=', '.join(vocab.object_labels),
        hazard_labels=', '.join(vocab.hazard_labels))


def response_schema(vocab: Vocab) -> Dict[str, Any]:
    """JSON schema of a reply (10.3), for Gemini's structured output."""
    return {
        'type': 'object',
        'properties': {
            'scene_type': {'type': 'string',
                           'enum': list(vocab.scene_types) + ['none']},
            'object_labels': {'type': 'array', 'items': {
                'type': 'string', 'enum': list(vocab.object_labels)}},
            'hazard_labels': {'type': 'array', 'items': {
                'type': 'string', 'enum': list(vocab.hazard_labels)}},
            'printed_person_visible': {'type': 'boolean'},
            'qr_visible': {'type': 'boolean'},
            'confidence': {'type': 'number', 'minimum': 0, 'maximum': 1},
            'evidence': {'type': 'string'},
        },
        'required': ['scene_type', 'object_labels', 'hazard_labels',
                     'printed_person_visible', 'qr_visible', 'confidence',
                     'evidence'],
    }


def _retry_after(headers) -> Optional[float]:
    try:
        return float(headers.get('Retry-After'))
    except (TypeError, ValueError):
        return None


class CourseBackend:
    """The course server: POST <url>/analyze, multipart (spec 12.1)."""

    name = 'course'

    def __init__(self, url: str, group_id: str, connect_timeout_s: float = 5.0,
                 session: Optional[requests.Session] = None) -> None:
        """Set the server and group."""
        self.url = url.rstrip('/')
        self.group_id = group_id
        self.connect_timeout_s = connect_timeout_s
        self._http = session or requests.Session()

    def query(self, jpeg: bytes, prompt: str, timeout_s: float) -> RawReply:
        """Send one image and prompt; return the reply text or the error."""
        t0 = time.monotonic()
        try:
            r = self._http.post(
                self.url + '/analyze',
                data={'group_id': self.group_id, 'prompt': prompt},
                files={'image': ('cell.jpg', jpeg, 'image/jpeg')},
                timeout=(self.connect_timeout_s, timeout_s))
        except requests.RequestException as e:
            return RawReply(False, error=f'{type(e).__name__}: {e}',
                            latency_s=time.monotonic() - t0)
        latency = time.monotonic() - t0
        try:
            body = r.json()
        except ValueError:
            body = None
        if r.status_code != 200 or not isinstance(body, dict) \
                or not body.get('success'):
            err = ''
            if isinstance(body, dict) and isinstance(body.get('error'), dict):
                e = body['error']
                err = f'{e.get("code", "")}: {e.get("message", "")}'
            return RawReply(False, error=f'HTTP {r.status_code} {err}'.strip(),
                            latency_s=latency,
                            retry_after_s=_retry_after(r.headers))
        result = body.get('result')
        if not isinstance(result, str):
            return RawReply(False, error='no result string', latency_s=latency)
        return RawReply(True, text=result, latency_s=latency)

    def healthy(self, timeout_s: float) -> bool:
        """GET /health answers 200 (circuit-breaker probe)."""
        try:
            return self._http.get(self.url + '/health',
                                  timeout=timeout_s).status_code == 200
        except requests.RequestException:
            return False


class GeminiBackend:
    """Gemini generateContent over REST with JSON output (spec 12.2)."""

    name = 'cloud'

    def __init__(self, model: str, api_key: str, schema: Dict[str, Any],
                 thinking_level: str = '', url: str = GEMINI_URL,
                 session: Optional[requests.Session] = None) -> None:
        """Set the model; api_key is kept private and never logged."""
        self.model = model
        self._key = api_key
        self._schema = schema
        self._thinking = thinking_level
        self._url = url.format(model=model)
        self._http = session or requests.Session()

    def body(self, jpeg: bytes, prompt: str) -> Dict[str, Any]:
        """Return the request body: prompt text and the inline JPEG."""
        config: Dict[str, Any] = {'responseMimeType': 'application/json',
                                  'responseJsonSchema': self._schema}
        if self._thinking:
            config['thinkingConfig'] = {'thinkingLevel': self._thinking}
        return {'contents': [{'role': 'user', 'parts': [
            {'text': prompt},
            {'inlineData': {'mimeType': 'image/jpeg',
                            'data': base64.b64encode(jpeg).decode('ascii')}},
        ]}], 'generationConfig': config}

    def query(self, jpeg: bytes, prompt: str, timeout_s: float) -> RawReply:
        """Send one image and prompt; return the reply text or the error."""
        t0 = time.monotonic()
        try:
            r = self._http.post(self._url, json=self.body(jpeg, prompt),
                                headers={'x-goog-api-key': self._key},
                                timeout=timeout_s)
        except requests.RequestException as e:
            # Never include the request (it carries the key) in errors.
            return RawReply(False, error=type(e).__name__,
                            latency_s=time.monotonic() - t0)
        latency = time.monotonic() - t0
        try:
            body = r.json()
        except ValueError:
            body = None
        if r.status_code != 200 or not isinstance(body, dict):
            msg = ''
            if isinstance(body, dict) and isinstance(body.get('error'), dict):
                msg = str(body['error'].get('status', '')) + ': ' + str(
                    body['error'].get('message', ''))[:200]
            return RawReply(False, error=f'HTTP {r.status_code} {msg}'.strip(),
                            latency_s=latency,
                            retry_after_s=_retry_after(r.headers))
        usage = {k: int(v) for k, v in body.get('usageMetadata', {}).items()
                 if isinstance(v, int)}
        try:
            cand = body['candidates'][0]
            parts = cand['content']['parts']
            text = ''.join(p.get('text', '') for p in parts
                           if not p.get('thought'))
        except (KeyError, IndexError, TypeError):
            reason = ''
            if isinstance(body.get('candidates'), list) and body['candidates']:
                reason = str(body['candidates'][0].get('finishReason', ''))
            return RawReply(False, error=f'no text in reply {reason}'.strip(),
                            latency_s=latency, usage=usage)
        return RawReply(True, text=text, latency_s=latency, usage=usage)

    def healthy(self, timeout_s: float) -> bool:
        """Not used: the cloud breaker uses a cooldown instead of a probe."""
        return True


class ReplayBackend:
    """
    Recorded replies for bag tests (spec 6.4).

    replies: cell (x, y) -> list of (raw text or None for a failure,
    latency_s). The n-th request for a cell gets the n-th reply, the last
    one repeated; a cell with no reply fails.
    """

    def __init__(self, name: str, replies: Dict[tuple, List[tuple]],
                 sleep: Callable[[float], None] = time.sleep) -> None:
        """Set the recorded replies."""
        self.name = name
        self._replies = replies
        self._count: Dict[tuple, int] = {}
        self._sleep = sleep
        self.cell = (0, 0)

    def query(self, jpeg: bytes, prompt: str, timeout_s: float) -> RawReply:
        """Answer for self.cell, set by the worker before each call."""
        recorded = self._replies.get(self.cell)
        if not recorded:
            return RawReply(False, error='no recorded reply for this cell')
        n = self._count.get(self.cell, 0)
        self._count[self.cell] = n + 1
        text, latency = recorded[min(n, len(recorded) - 1)]
        self._sleep(min(latency, timeout_s))
        if text is None:
            return RawReply(False, error='recorded failure', latency_s=latency)
        return RawReply(True, text=text, latency_s=latency)

    def healthy(self, timeout_s: float) -> bool:
        """Return True: a replay is never down."""
        return True


class BoxReplayBackend:
    """
    Recorded scene-box replies for bag tests (spec 10.9).

    replies: camera -> list of (stamp, raw text or None, latency_s). The
    worker sets self.cell to (camera, stamp) before each call; the reply
    recorded for the nearest stamp within tolerance_s answers it.
    """

    def __init__(self, name: str, replies: Dict[str, List[tuple]],
                 tolerance_s: float = 0.05,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        """Set the recorded replies."""
        self.name = name
        self._replies = {c: sorted(r) for c, r in replies.items()}
        self._tol = tolerance_s
        self._sleep = sleep
        self.cell = ('', 0.0)

    def query(self, jpeg: bytes, prompt: str, timeout_s: float) -> RawReply:
        """Answer for self.cell = (camera, stamp)."""
        camera, stamp = self.cell
        recorded = self._replies.get(camera, [])
        best = min(recorded, key=lambda r: abs(r[0] - stamp), default=None)
        if best is None or abs(best[0] - stamp) > self._tol:
            return RawReply(False, error='no recorded reply for this frame')
        _, text, latency = best
        self._sleep(min(latency, timeout_s))
        if text is None:
            return RawReply(False, error='recorded failure', latency_s=latency)
        return RawReply(True, text=text, latency_s=latency)

    def healthy(self, timeout_s: float) -> bool:
        """Return True: a replay is never down."""
        return True


class CircuitBreaker:
    """
    Opens after fail_limit consecutive failures (spec 12.4).

    While open, requests are dropped. mode 'probe' (course): closes when a
    health probe, at most every period_s, succeeds. mode 'cooldown'
    (cloud): after period_s one request is let through; it closes the
    breaker if it succeeds, else the cooldown restarts. Time is passed in.
    """

    def __init__(self, fail_limit: int, mode: str, period_s: float) -> None:
        """Start closed."""
        if mode not in ('probe', 'cooldown'):
            raise ValueError('mode must be probe or cooldown')
        self.fail_limit = fail_limit
        self.mode = mode
        self.period_s = period_s
        self.open = False
        self._fails = 0
        self._opened_at = 0.0
        self._last_probe = float('-inf')
        self._trial = False

    def allow(self, now: float) -> bool:
        """Whether a request may be sent now."""
        if not self.open:
            return True
        if self.mode == 'cooldown' and not self._trial and \
                now - self._opened_at >= self.period_s:
            self._trial = True
            return True
        return False

    def probe_due(self, now: float) -> bool:
        """Whether an open 'probe' breaker should probe now."""
        return (self.open and self.mode == 'probe'
                and now - self._last_probe >= self.period_s)

    def on_probe(self, ok: bool, now: float) -> bool:
        """Record a probe; return True if the breaker closed."""
        self._last_probe = now
        if ok and self.open:
            self.open, self._fails = False, 0
            return True
        return False

    def record(self, ok: bool, now: float) -> Optional[str]:
        """Record a request outcome; return 'opened' or 'closed' on change."""
        if ok:
            self._fails = 0
            self._trial = False
            if self.open:
                self.open = False
                return 'closed'
            return None
        self._fails += 1
        if self.open:
            self._trial = False
            self._opened_at = now
            return None
        if self._fails >= self.fail_limit:
            self.open = True
            self._opened_at = now
            self._last_probe = now
            return 'opened'
        return None


@dataclass
class Job:
    """One request for one backend."""

    request_id: int
    cell: tuple
    jpeg: bytes
    meta: Any = None                  # passed back with the result


@dataclass
class Result:
    """A worker's answer to one job."""

    backend: str
    job: Job
    reply: RawReply
    attempts: int


class BackendWorker:
    """
    One backend on its own thread (spec 6.4, 12.4).

    submit() never blocks: the queue holds max_queue jobs, oldest dropped
    (with a failed result).
    Each job gets timeout_s per attempt and `retries` more attempts, then
    fails. With the breaker open, jobs are dropped at once (on_result with
    an error), not queued. on_result and on_breaker are called on the
    worker thread.
    """

    def __init__(self, backend, prompt: str, timeout_s: float, retries: int,
                 max_queue: int, breaker: CircuitBreaker,
                 on_result: Callable[[Result], None],
                 on_breaker: Callable[[str, str], None] = lambda b, s: None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        """Start the thread."""
        self.backend = backend
        self.prompt = prompt
        self.timeout_s = timeout_s
        self.retries = retries
        self.breaker = breaker
        self._on_result = on_result
        self._on_breaker = on_breaker
        self._clock = clock
        self._queue: Deque[Job] = deque()
        self._max_queue = max_queue
        self._cond = threading.Condition()
        self._stop = False
        self.dropped = 0
        self.in_flight = 0
        self.max_in_flight = 0
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name=f'vlm_{backend.name}')
        self._thread.start()

    def submit(self, job: Job) -> bool:
        """
        Queue a job; False if the breaker dropped it.

        Every dropped job (breaker open, or pushed out of a full queue)
        gets a failed result, so the caller never waits for it.
        """
        failed = []
        with self._cond:
            if self.breaker.open and not self.breaker.allow(self._clock()):
                failed.append((job, 'circuit breaker open'))
            else:
                if len(self._queue) >= self._max_queue:
                    failed.append((self._queue.popleft(),
                                   'dropped: queue full'))
                self._queue.append(job)
                self._cond.notify()
            self.dropped += len(failed)
        for old, reason in failed:
            self._on_result(Result(self.backend.name, old,
                                   RawReply(False, error=reason), 0))
        return not failed or failed[0][0] is not job

    def _run(self) -> None:
        while True:
            with self._cond:
                while not self._queue and not self._stop:
                    self._cond.wait(0.5)
                    if self.breaker.probe_due(self._clock()):
                        break
                if self._stop:
                    return
                job = self._queue.popleft() if self._queue else None
            if job is None:
                self._probe()
                continue
            self._handle(job)

    def _probe(self) -> None:
        ok = self.backend.healthy(self.timeout_s)
        if self.breaker.on_probe(ok, self._clock()):
            self._on_breaker(self.backend.name, 'closed')

    def _handle(self, job: Job) -> None:
        if hasattr(self.backend, 'cell'):
            self.backend.cell = job.cell
        reply, attempts = RawReply(False, error='not sent'), 0
        for attempts in range(1, self.retries + 2):
            self.in_flight += 1
            self.max_in_flight = max(self.max_in_flight, self.in_flight)
            try:
                reply = self.backend.query(job.jpeg, self.prompt,
                                           self.timeout_s)
            finally:
                self.in_flight -= 1
            if reply.ok or self._stop:
                break
        change = self.breaker.record(reply.ok, self._clock())
        if change:
            self._on_breaker(self.backend.name, change)
        self._on_result(Result(self.backend.name, job, reply, attempts))

    def close(self) -> None:
        """Stop the thread (an in-flight call finishes first)."""
        with self._cond:
            self._stop = True
            self._cond.notify_all()
        self._thread.join(timeout=self.timeout_s * (self.retries + 1) + 1.0)


def load_replay_file(path: str) -> Dict[str, Dict[tuple, List[tuple]]]:
    """
    Read a reply file saved by tools/vlm_eval.py.

    JSON lines with backend, cell [x, y], ok, text, latency_s; returns
    backend -> cell -> [(text or None, latency_s)] in file order. Scene-box
    lines (kind "box") are skipped: see load_box_replay().
    """
    out: Dict[str, Dict[tuple, List[tuple]]] = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            if not line.strip():
                continue
            d = json.loads(line)
            if d.get('kind') == 'box':
                continue
            cell = tuple(d['cell'])
            out.setdefault(d['backend'], {}).setdefault(cell, []).append(
                (d['text'] if d.get('ok') else None,
                 float(d.get('latency_s', 0.0))))
    return out


def load_box_replay(path: str) -> Dict[str, Dict[str, List[tuple]]]:
    """
    Scene-box lines of a reply file (kind "box").

    JSON lines with kind "box", backend, camera, stamp, ok, text,
    latency_s; returns backend -> camera -> [(stamp, text or None,
    latency_s)].
    """
    out: Dict[str, Dict[str, List[tuple]]] = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            if not line.strip():
                continue
            d = json.loads(line)
            if d.get('kind') != 'box':
                continue
            out.setdefault(d['backend'], {}).setdefault(d['camera'], []).append(
                (float(d['stamp']), d['text'] if d.get('ok') else None,
                 float(d.get('latency_s', 0.0))))
    return out


def estimate_cost_usd(usage: Dict[str, int], price_in_per_m: float,
                      price_out_per_m: float) -> float:
    """Cost of one Gemini call from its usageMetadata (output incl. thinking)."""
    tokens_in = usage.get('promptTokenCount', 0)
    tokens_out = usage.get('candidatesTokenCount', 0) + \
        usage.get('thoughtsTokenCount', 0)
    return (tokens_in * price_in_per_m + tokens_out * price_out_per_m) / 1e6


def mean(values: Sequence[float]) -> float:
    """Mean, 0 for an empty list."""
    return sum(values) / len(values) if values else 0.0
