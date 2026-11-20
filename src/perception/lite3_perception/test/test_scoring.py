"""
P5 gate S1 and the delivery rules: core/scoring.py.

The booklet examples (v5.1 p. 12) are copied as JSON text and compared with
the built payloads as text, so key order, "" and null are checked too.
"""

import json
import os

from lite3_perception.core.competition import load_competition
from lite3_perception.core.scoring import (
    ACCEPTED, build_payload, DeliveryQueue, FAILING, is_placeholder, Outcome,
    parse_response, payload_text, practice_feedback, REJECTED, Submission,
    validate_payload)
import pytest

SHIPPED = os.path.join(os.path.dirname(__file__), '..', 'config',
                       'competition.yaml')

# Booklet v5.1 p. 12, verbatim apart from whitespace.
BOOKLET = {
    'M01': '{"group_id": "group01_A7K2", "task_id": "M01", "task_type": '
           '"object", "scene_type": "clinic", "label": "medical_kit", '
           '"pos": [3.06, 2.04], "message": ""}',
    'M02': '{"group_id": "group01_A7K2", "task_id": "M02", "task_type": '
           '"hazard", "scene_type": "kitchen", "label": "high_voltage", '
           '"pos": [4.08, 2.04], "message": ""}',
    'M03': '{"group_id": "group01_A7K2", "task_id": "M03", "task_type": '
           '"survivor", "scene_type": "kitchen", "label": "", '
           '"pos": [2.04, 3.06], "message": ""}',
    'M04': '{"group_id": "group01_A7K2", "task_id": "M04", "task_type": '
           '"qr", "scene_type": "kitchen", "label": "", "pos": null, '
           '"message": "My friend is in the market."}',
    'M05': '{"group_id": "group01_A7K2", "task_id": "M05", "task_type": '
           '"survivor", "scene_type": "market", "label": "", '
           '"pos": [3.06, 3.06], "message": ""}',
}
SUBMISSIONS = {
    'M01': Submission('M01', 'object', 'clinic', 'medical_kit',
                      (3.0600001, 2.04)),
    'M02': Submission('M02', 'hazard', 'kitchen', 'high_voltage',
                      (4.08, 2.0399999)),
    'M03': Submission('M03', 'survivor', 'kitchen', pos=(2.04, 3.06)),
    'M04': Submission('M04', 'qr', 'kitchen',
                      message='My friend is in the market.'),
    'M05': Submission('M05', 'survivor', 'market', pos=(3.06, 3.06)),
}


@pytest.fixture(scope='module')
def comp():
    c = load_competition(SHIPPED)
    # The booklet examples use the booklet's group ID.
    return c.__class__(**{**c.__dict__, 'group_id': 'group01_A7K2'})


@pytest.mark.parametrize('task', sorted(BOOKLET))
def test_payload_matches_booklet_exactly(task, comp):
    payload = build_payload('group01_A7K2', SUBMISSIONS[task])
    assert payload_text(payload) == BOOKLET[task]
    assert validate_payload(payload, comp) == []


def test_shipped_group_id_is_registered():
    c = load_competition(SHIPPED)
    assert c.group_id == 'group09_80ob' and not is_placeholder(c.group_id)
    assert is_placeholder('group00_XXXX')


def _broken(task, **changes):
    payload = json.loads(BOOKLET[task])
    payload.update(changes)
    return payload


@pytest.mark.parametrize('payload, fragment', [
    (_broken('M01', scene_type='bedroom'), 'scene_type'),
    (_broken('M01', scene_type=''), 'scene_type'),
    (_broken('M01', label='high_voltage'), 'object_labels'),
    (_broken('M02', label='food'), 'hazard_labels'),
    (_broken('M03', label='survivor'), 'label must be ""'),
    (_broken('M03', pos=None), 'pos'),
    (_broken('M03', pos=[1.0]), 'pos'),
    (_broken('M03', pos=[1.0, float('nan')]), 'pos'),
    (_broken('M03', message='hi'), 'message'),
    (_broken('M04', message=''), 'QR text'),
    (_broken('M04', pos=[1, 2, 3]), 'pos'),
    (_broken('M01', task_type='hazard'), 'task_type'),
    (_broken('M01', task_id='M09'), 'unknown task_id'),
    (_broken('M01', group_id='group01'), 'group##_XXXX'),
    (_broken('M01', group_id='group02_A7K2'), 'differs'),
    (_broken('M01', label=None), 'string'),
    ({'task_id': 'M01'}, 'keys'),
])
def test_invalid_payloads_rejected(payload, fragment, comp):
    errors = validate_payload(payload, comp)
    assert errors and any(fragment in e for e in errors), errors


def test_qr_without_scene_or_pos_is_valid(comp):
    payload = build_payload('group01_A7K2',
                            Submission('M04', 'qr', message='Hello.'))
    assert payload['scene_type'] == '' and payload['pos'] is None
    assert validate_payload(payload, comp) == []


@pytest.mark.parametrize('code, body, error, kind, reason', [
    (200, '{"status": "accepted", "group_id": "group01", "task_id": "M01", '
          '"message": "Submission recorded"}', '', ACCEPTED,
     'Submission recorded'),
    (200, '{"status": "rejected", "group_id": "group01", "task_id": "M01", '
          '"reason": "Invalid scene_type"}', '', REJECTED,
     'Invalid scene_type'),
    (422, '{"status": "rejected", "reason": "Invalid label"}', '', REJECTED,
     'Invalid label'),
    (400, 'Bad Request', '', REJECTED, 'HTTP 400'),
    (404, '{"detail": "Not Found"}', '', REJECTED, 'HTTP 404'),
    (500, '{"status": "accepted"}', '', FAILING, 'HTTP 500'),
    (503, '', '', FAILING, 'HTTP 503'),
    (200, '<html>', '', FAILING, 'unparseable'),
    (200, '{"status": "queued"}', '', FAILING, 'unexpected'),
    (None, None, 'timeout', FAILING, 'timeout'),
])
def test_parse_response(code, body, error, kind, reason):
    out = parse_response(code, body, error)
    assert out.kind == kind and reason in out.reason


def test_practice_feedback_any_booleans():
    body = {'status': 'accepted', 'task_id': 'M01', 'scene_type': True,
            'evaluation': {'label': True, 'pos': False}, 'score': 5}
    assert practice_feedback(body) == \
        'scene_type=true evaluation.label=true evaluation.pos=false'
    assert parse_response(200, json.dumps(body)).feedback.startswith(
        'scene_type=true')
    assert practice_feedback({'status': 'accepted'}) == ''
    assert practice_feedback('not a dict') == ''


def _p(task, scene='kitchen'):
    return build_payload('group09_80ob', Submission(task, 'survivor', scene,
                                                    pos=(1.02, 0.0)))


def test_queue_order_one_in_flight_and_latest_per_task():
    q = DeliveryQueue()
    q.submit(_p('M03'))
    q.submit(_p('M05'))
    q.submit(_p('M03', 'market'))           # replaces, and requeues after M05
    first = q.next_due(0.0)
    assert first.task_id == 'M05'
    assert q.next_due(0.0) is None           # one in flight
    q.finish(Outcome(ACCEPTED), 0.1)
    second = q.next_due(0.1)
    assert second.payload['scene_type'] == 'market'
    q.finish(Outcome(ACCEPTED), 0.2)
    assert q.next_due(0.2) is None and not q.busy()


def test_backoff_1_2_4_capped_at_5():
    q = DeliveryQueue((1.0, 2.0, 4.0), 5.0)
    q.submit(_p('M03'))
    t, delays = 0.0, []
    for _ in range(5):
        e = q.next_due(t)
        assert e is not None
        ev = q.finish(Outcome(FAILING, 'timeout'), t)
        assert ev.status == FAILING and ev.attempts == e.attempts
        delays.append(q.next_ready_at() - t)
        t = q.next_ready_at()
        assert q.next_due(t - 0.01) is None
    assert delays == [1.0, 2.0, 4.0, 5.0, 5.0]


def test_newer_payload_supersedes_retrying_one():
    q = DeliveryQueue()
    q.submit(_p('M03'))
    q.next_due(0.0)
    q.submit(_p('M03', 'market'))
    ev = q.finish(Outcome(FAILING, 'timeout'), 0.5)
    assert 'superseded' in ev.detail
    nxt = q.next_due(0.5)                    # no backoff for the newer one
    assert nxt.payload['scene_type'] == 'market' and nxt.attempts == 1
    q.finish(Outcome(ACCEPTED), 0.6)
    assert not q.busy()


def test_rejected_is_not_retried():
    q = DeliveryQueue()
    q.submit(_p('M03'))
    q.next_due(0.0)
    ev = q.finish(Outcome(REJECTED, 'Invalid scene_type'), 0.1)
    assert ev.status == REJECTED and not q.busy()


def test_accepted_payload_never_resent():
    q = DeliveryQueue()
    q.submit(_p('M03'))
    q.next_due(0.0)
    q.finish(Outcome(ACCEPTED), 0.1)
    ev = q.submit(_p('M03'))
    assert ev.status == ACCEPTED and 'not resent' in ev.detail
    assert q.next_due(10.0) is None


def test_return_to_accepted_while_other_in_flight_is_sent_again():
    q = DeliveryQueue()
    q.submit(_p('M03'))
    q.next_due(0.0)
    q.finish(Outcome(ACCEPTED), 0.1)         # kitchen accepted
    q.submit(_p('M03', 'market'))
    q.next_due(0.2)                          # market in flight
    ev = q.submit(_p('M03'))                 # back to kitchen
    assert ev.status == 'pending'
    q.finish(Outcome(ACCEPTED), 0.3)         # market accepted
    again = q.next_due(0.3)
    assert again is not None and again.payload['scene_type'] == 'kitchen'


def test_accepted_in_flight_drops_identical_queued_copy():
    q = DeliveryQueue()
    q.submit(_p('M03'))
    q.next_due(0.0)
    q.submit(_p('M03', 'market'))
    q.submit(_p('M03'))                      # same as the one in flight
    q.finish(Outcome(ACCEPTED), 0.1)
    assert q.next_due(0.1) is None and not q.busy()


def test_finish_without_flight_raises():
    with pytest.raises(RuntimeError):
        DeliveryQueue().finish(Outcome(ACCEPTED), 0.0)
