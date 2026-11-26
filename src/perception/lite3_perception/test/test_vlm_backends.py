"""P4: VLM backends, circuit breaker and worker (core/vlm_backends.py)."""

import json
import os
import tempfile
import threading
import time

import cv2
from lite3_perception.core import vlm_backends as vb
from lite3_perception.core.competition import load_competition
from mock_vlm import GOOD, MockCourse
import numpy as np
import pytest

VOCAB = load_competition(os.path.join(
    os.path.dirname(__file__), '..', 'config', 'competition.yaml')).vocab
JPEG = cv2.imencode('.jpg', np.full((768, 1024, 3), 90, np.uint8))[1] \
    .tobytes()


def test_build_prompt_inserts_vocabularies():
    p = vb.build_prompt('scenes {scene_types}; objects {object_labels}; '
                        'hazards {hazard_labels}; {{json}}', VOCAB)
    assert 'kitchen, market' in p and 'hand_tools' in p
    assert 'high_voltage' in p and '{json}' in p


def test_course_request_format_and_reply():
    m = MockCourse()
    try:
        be = vb.CourseBackend(m.url, 'group09_80ob')
        r = be.query(JPEG, 'Describe.', 5.0)
        assert r.ok and r.text == GOOD
        (req,) = m.requests
        assert req['path'] == '/analyze'
        assert req['fields'] == {'group_id': 'group09_80ob',
                                 'prompt': 'Describe.'}
        assert req['image_size'] == (1024, 768)
        assert be.healthy(1.0)
        m.health_code = 503
        assert not be.healthy(1.0)
    finally:
        m.close()


@pytest.mark.parametrize('step, fragment', [
    (('http', 413, {'success': False, 'error': {
        'code': 'image_dimensions_exceeded', 'message': 'resize'}}),
     'image_dimensions_exceeded'),
    (('http', 500, {}), 'HTTP 500'),
    (('garbage',), 'HTTP 200'),
    (('http', 200, {'success': True, 'result': 3}), 'no result'),
])
def test_course_errors(step, fragment):
    m = MockCourse()
    m.script = [step]
    try:
        r = vb.CourseBackend(m.url, 'g').query(JPEG, 'x', 5.0)
        assert not r.ok and fragment in r.error
    finally:
        m.close()


def test_breaker_probe_mode():
    b = vb.CircuitBreaker(3, 'probe', 5.0)
    assert b.record(False, 0.0) is None and b.record(False, 1.0) is None
    assert b.record(False, 2.0) == 'opened'
    assert not b.allow(3.0) and not b.probe_due(3.0)
    assert b.probe_due(7.1)
    assert not b.on_probe(False, 7.1) and b.open
    assert b.on_probe(True, 12.2) and not b.open and b.allow(12.3)


def test_breaker_cooldown_mode():
    b = vb.CircuitBreaker(2, 'cooldown', 10.0)
    b.record(False, 0.0)
    assert b.record(False, 0.0) == 'opened'
    assert not b.allow(5.0)
    assert b.allow(10.0) and not b.allow(10.1)      # one trial only
    assert b.record(False, 11.0) is None and b.open  # cooldown restarts
    assert not b.allow(15.0) and b.allow(21.0)
    assert b.record(True, 22.0) == 'closed'


class Collector:
    def __init__(self):
        self.results, self.breaker = [], []
        self.lock = threading.Lock()

    def on_result(self, r):
        with self.lock:
            self.results.append(r)

    def on_breaker(self, name, change):
        self.breaker.append((name, change))


def wait(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


def _worker(backend, c, timeout_s=0.3, retries=1, max_queue=3,
            breaker=None):
    return vb.BackendWorker(
        backend, 'p', timeout_s, retries, max_queue,
        breaker or vb.CircuitBreaker(3, 'probe', 0.2), c.on_result,
        c.on_breaker)


def test_worker_timeout_retry_then_failure():
    m = MockCourse()
    m.script = [('slow', 0.6, GOOD)]
    c = Collector()
    w = _worker(vb.CourseBackend(m.url, 'g'), c)
    try:
        w.submit(vb.Job(1, (0, 0), JPEG))
        assert wait(lambda: c.results)
        r = c.results[0]
        assert not r.reply.ok and r.attempts == 2 and r.backend == 'course'
        assert len(m.requests) == 2
    finally:
        w.close()
        m.close()


def test_worker_retry_succeeds():
    m = MockCourse()
    m.script = [('http', 502, {}), ('ok', GOOD)]
    c = Collector()
    w = _worker(vb.CourseBackend(m.url, 'g'), c)
    try:
        w.submit(vb.Job(1, (0, 0), JPEG))
        assert wait(lambda: c.results)
        assert c.results[0].reply.ok and c.results[0].attempts == 2
    finally:
        w.close()
        m.close()


def test_worker_breaker_opens_drops_and_recovers_by_probe():
    m = MockCourse()
    m.script = [('http', 500, {})]
    m.health_code = 503
    c = Collector()
    w = _worker(vb.CourseBackend(m.url, 'g'), c, retries=0)
    try:
        for i in range(3):
            w.submit(vb.Job(i, (0, 0), JPEG))
        assert wait(lambda: ('course', 'opened') in c.breaker)
        n = len(m.requests)
        w.submit(vb.Job(9, (0, 0), JPEG))          # dropped at once
        assert wait(lambda: any(r.job.request_id == 9 for r in c.results))
        assert 'breaker open' in c.results[-1].reply.error
        assert len(m.requests) == n
        m.health_code = 200
        m.script = [('ok', GOOD)]
        assert wait(lambda: ('course', 'closed') in c.breaker, 3.0)
        w.submit(vb.Job(10, (0, 0), JPEG))
        assert wait(lambda: c.results[-1].job.request_id == 10
                    and c.results[-1].reply.ok)
    finally:
        w.close()
        m.close()


def test_worker_queue_drops_oldest_and_one_in_flight():
    m = MockCourse()
    m.script = [('slow', 0.3, GOOD)]
    c = Collector()
    w = _worker(vb.CourseBackend(m.url, 'g'), c, timeout_s=2.0,
                max_queue=2)
    try:
        w.submit(vb.Job(0, (0, 0), JPEG))
        assert wait(lambda: len(m.requests) == 1)     # job 0 in flight
        for i in range(1, 5):
            w.submit(vb.Job(i, (0, 0), JPEG))
        assert wait(lambda: len(c.results) == 5, 5.0)
        ok = [r.job.request_id for r in c.results if r.reply.ok]
        dropped = [r.job.request_id for r in c.results if not r.reply.ok]
        assert ok == [0, 3, 4] and dropped == [1, 2]
        assert all('queue full' in r.reply.error for r in c.results
                   if not r.reply.ok)
        assert m.max_concurrent == 1 and w.max_in_flight == 1
    finally:
        w.close()
        m.close()


def test_replay_backend_order_repeat_and_unknown_cell():
    slept = []
    be = vb.ReplayBackend('course', {(1, 0): [('A', 0.5), (None, 0.1),
                                              ('C', 0.2)]}, slept.append)
    be.cell = (1, 0)
    texts = [be.query(b'', '', 8.0) for _ in range(4)]
    assert [t.text for t in texts] == ['A', '', 'C', 'C']
    assert [t.ok for t in texts] == [True, False, True, True]
    assert slept == [0.5, 0.1, 0.2, 0.2]
    be.cell = (5, 5)
    assert not be.query(b'', '', 8.0).ok


def test_load_replay_file():
    path = os.path.join(tempfile.mkdtemp(), 'replies.jsonl')
    with open(path, 'w') as f:
        for d in ({'backend': 'cloud', 'cell': [0, 1], 'ok': True,
                   'text': 'T1', 'latency_s': 1.5},
                  {'backend': 'cloud', 'cell': [0, 1], 'ok': False,
                   'text': '', 'latency_s': 8.0},
                  {'backend': 'course', 'cell': [1, 1], 'ok': True,
                   'text': 'T2', 'latency_s': 3.0}):
            f.write(json.dumps(d) + '\n')
    out = vb.load_replay_file(path)
    assert out['cloud'][(0, 1)] == [('T1', 1.5), (None, 8.0)]
    assert out['course'][(1, 1)] == [('T2', 3.0)]


def test_box_replay_answers_the_nearest_frame_within_tolerance():
    b = vb.BoxReplayBackend('course', {'front': [(5.0, 'A', 0.0),
                                                 (6.0, None, 0.0)]},
                            tolerance_s=0.05, sleep=lambda s: None)
    b.cell = ('front', 5.02)
    assert b.query(b'', '', 1.0).text == 'A'
    b.cell = ('front', 6.0)
    assert not b.query(b'', '', 1.0).ok
    b.cell = ('front', 5.5)
    assert 'no recorded reply' in b.query(b'', '', 1.0).error
    b.cell = ('left', 5.0)
    assert not b.query(b'', '', 1.0).ok


def test_reply_file_keeps_cell_and_box_lines_apart():
    path = os.path.join(tempfile.mkdtemp(), 'r.jsonl')
    with open(path, 'w') as f:
        f.write(json.dumps({'backend': 'course', 'cell': [1, 0], 'ok': True,
                            'text': 'C', 'latency_s': 0.1}) + '\n')
        f.write(json.dumps({'kind': 'box', 'backend': 'course',
                            'camera': 'left', 'stamp': 3.5, 'ok': True,
                            'text': 'B', 'latency_s': 0.2}) + '\n')
    assert vb.load_replay_file(path) == {'course': {(1, 0): [('C', 0.1)]}}
    assert vb.load_box_replay(path) == {'course': {'left': [(3.5, 'B', 0.2)]}}


class _Clock:
    def __init__(self):
        self.t = 100.0
        self.slept = []

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.slept.append(round(s, 3))
        self.t += s


def test_gate_spaces_request_starts():
    c = _Clock()
    g = vb.GroupGate(2.5, c, c.sleep)
    assert g.acquire()
    c.t += 1.0                       # a 1 s answer
    g.release()
    assert g.acquire()               # waits the remaining 1.5 s
    c.t += 4.0
    g.release()
    assert g.acquire()               # 4 s after the start: no wait
    g.release()
    assert c.slept == [1.5]


def test_gate_one_at_a_time_and_priority_first():
    g = vb.GroupGate(0.0)
    order, started = [], threading.Event()
    assert g.acquire(0)              # a cell query in progress

    def waiter(prio, name):
        started.set()
        if g.acquire(prio):
            order.append(name)
            time.sleep(0.05)
            g.release()
    low = threading.Thread(target=waiter, args=(0, 'cell'))
    low.start()
    time.sleep(0.1)
    high = threading.Thread(target=waiter, args=(1, 'box'))
    high.start()
    time.sleep(0.1)
    assert order == []               # nothing while one is in progress
    g.release()
    low.join(2)
    high.join(2)
    assert order == ['box', 'cell']


def test_gate_close_releases_waiters():
    g = vb.GroupGate(0.0)
    assert g.acquire()
    out = []
    t = threading.Thread(target=lambda: out.append(g.acquire()))
    t.start()
    time.sleep(0.1)
    g.close()
    t.join(2)
    assert out == [False] and not g.acquire()


class _Script:
    name = 'course'

    def __init__(self, replies):
        self.replies, self.calls = list(replies), 0

    def query(self, jpeg, prompt, timeout_s):
        self.calls += 1
        self.prompt = prompt
        return self.replies.pop(0) if self.replies else \
            vb.RawReply(True, text='{}')

    def healthy(self, timeout_s):
        return True


def test_worker_resends_a_429_without_a_breaker_failure():
    busy = vb.RawReply(False, error='HTTP 429 group_busy: in progress')
    be = _Script([busy, busy, vb.RawReply(True, text='ok')])
    results = []
    w = vb.BackendWorker(be, 'P', 1.0, 0, 3, vb.CircuitBreaker(1, 'probe', 5),
                         results.append, gate=vb.GroupGate(0.01))
    try:
        w.submit(vb.Job(1, (0, 0), b'', prompt='per job'))
        assert _wait(lambda: results)
    finally:
        w.close()
    (r,), = [results]
    assert r.reply.ok and be.calls == 3 and w.refused == 2
    assert not w.breaker.open and be.prompt == 'per job'


def test_worker_gives_up_after_cooldown_retries():
    busy = vb.RawReply(False, error='HTTP 429 group_cooldown: wait')
    be = _Script([busy] * 10)
    results = []
    w = vb.BackendWorker(be, 'P', 1.0, 0, 3, vb.CircuitBreaker(3, 'probe', 5),
                         results.append, gate=vb.GroupGate(0.01),
                         cooldown_retries=2)
    try:
        w.submit(vb.Job(1, (0, 0), b''))
        assert _wait(lambda: results)
    finally:
        w.close()
    assert not results[0].reply.ok and be.calls == 3


def _wait(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()
