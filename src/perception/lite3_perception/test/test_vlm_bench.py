"""core/vlm_bench.py: box prompt formats, reply checks, latency summary."""

import json

from lite3_perception.core import scene_boxes as sb
from lite3_perception.core import vlm_bench as bench
from lite3_perception.core.vlm_backends import RawReply
import pytest

SCENES = ('kitchen', 'market')
OBJECTS = ('food', 'utensils')
HAZARDS = ('flammable',)
LABELS = sb.box_labels(OBJECTS, HAZARDS)


def test_prompts_per_format():
    base = bench.box_prompt('box2d', SCENES, OBJECTS, HAZARDS, 1024, 576)
    assert base == sb.build_box_prompt(SCENES, OBJECTS, HAZARDS)
    xyxy = bench.box_prompt('xyxy_px', SCENES, OBJECTS, HAZARDS, 1024, 576)
    assert '"box_2d"' not in xyxy and '1024 x 576' in xyxy
    assert '[x_min, y_min, x_max, y_max]' in xyxy
    with pytest.raises(ValueError):
        bench.box_prompt('polygon', SCENES, OBJECTS, HAZARDS, 1, 1)


def test_box2d_reply_to_frame_pixels():
    text = json.dumps({'items': [
        {'label': 'food', 'scene_type': 'kitchen',
         'box_2d': [500, 0, 1000, 500]},
        {'label': 'sofa', 'scene_type': 'kitchen', 'box_2d': [0, 0, 10, 10]},
        {'label': 'food', 'scene_type': 'kitchen', 'box_2d': [0, 0, 2000, 10]},
        {'label': 'food', 'box_2d': [0, 0, 5, 5]},
    ]})
    r = bench.analyse_box_reply(text, 'box2d', 1024, 576, 1280, 720,
                                LABELS, SCENES)
    assert r.json_ok and r.n_items == 4
    assert (r.n_wellformed, r.n_label_ok, r.n_in_range) == (3, 2, 2)
    assert r.style == 'beyond'                 # 2000 is past the 1024 px side
    a = r.items[0]
    assert (a.cx, a.cy, a.w, a.h) == (320.0, 540.0, 640.0, 360.0)


def test_xyxy_reply_scaled_from_sent_to_frame():
    text = '```json\n' + json.dumps({'items': [
        {'label': 'utensils', 'scene_type': 'kitchen',
         'box': [0, 0, 512, 288]}]}) + '\n```'
    r = bench.analyse_box_reply(text, 'xyxy_px', 1024, 576, 1280, 720,
                                LABELS, SCENES)
    assert r.json_ok and r.fenced and r.n_in_range == 1
    assert r.style == 'thousand'               # numbers <= 1000
    (it,) = r.items
    assert (it.cx, it.cy, it.w, it.h) == (320.0, 180.0, 640.0, 360.0)


@pytest.mark.parametrize('text, error', [
    ('Sorry, I cannot help.', 'not JSON'),
    ('{"boxes": []}', 'no "items"'),
    ('', 'not JSON'),
])
def test_bad_replies(text, error):
    r = bench.analyse_box_reply(text, 'box2d', 10, 10, 10, 10, LABELS,
                                SCENES)
    assert not r.json_ok and error in r.error and r.items == []


def test_wrong_field_name_is_not_wellformed():
    text = json.dumps({'items': [{'label': 'food', 'scene_type': 'kitchen',
                                  'box': [1, 2, 3, 4]}]})
    r = bench.analyse_box_reply(text, 'box2d', 10, 10, 10, 10, LABELS,
                                SCENES)
    assert r.json_ok and r.n_items == 1 and r.n_wellformed == 0


@pytest.mark.parametrize('values, style', [
    ([], 'none'), ([0.1, 0.9], 'unit'), ([3, 1000], 'thousand'),
    ([3, 1020], 'pixels'), ([3, 5000], 'beyond')])
def test_coord_style(values, style):
    assert bench.coord_style(values, 1024, 768) == style


def test_latency_summary():
    s = bench.latency_summary([3.0, 1.0, 2.0, None])
    assert (s['n'], s['median'], s['min'], s['max']) == (3, 2.0, 1.0, 3.0)
    assert bench.latency_summary([]) == {'n': 0}
    assert 'median 2.00 s' in bench.format_latency(s)
    assert bench.format_latency({'n': 0}) == 'no values'


def test_xyxy_items_converted_to_box2d():
    text = json.dumps({'items': [{'label': 'food', 'scene_type': 'kitchen',
                                  'box': [0, 0, 512, 288]}]})
    r = bench.analyse_box_reply(text, 'xyxy_px', 1024, 576, 1280, 720,
                                LABELS, SCENES)
    assert r.box2d_items == [{'label': 'food', 'scene_type': 'kitchen',
                              'box_2d': [0.0, 0.0, 500.0, 500.0]}]


class FakeClock:
    def __init__(self):
        self.t, self.slept = 0.0, []

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.slept.append(round(s, 3))
        self.t += s


def test_pacer_keeps_starts_apart():
    c = FakeClock()
    p = bench.Pacer(2.5, c, c.sleep)
    p.wait()                       # first: no wait
    c.t += 1.0                     # a 1 s reply
    p.wait()
    c.t += 4.0                     # a 4 s reply: no wait needed
    p.wait()
    assert c.slept == [1.5]


class ScriptBackend:
    def __init__(self, replies):
        self.replies, self.calls = list(replies), 0

    def query(self, jpeg, prompt, timeout_s):
        self.calls += 1
        return self.replies.pop(0)


def test_query_paced_resends_after_a_cooldown_refusal():
    c = FakeClock()
    busy = RawReply(False, error='HTTP 429 group_cooldown: wait')
    be = ScriptBackend([busy, busy, RawReply(True, text='{}')])
    reply, refused = bench.query_paced(be, b'', 'p', 5.0,
                                       bench.Pacer(2.5, c, c.sleep))
    assert reply.ok and refused == 2 and be.calls == 3
    assert c.slept == [2.5, 2.5]


def test_query_paced_gives_up_and_does_not_resend_other_errors():
    c = FakeClock()
    busy = RawReply(False, error='HTTP 429 group_cooldown: wait')
    be = ScriptBackend([busy] * 5)
    reply, refused = bench.query_paced(be, b'', 'p', 5.0,
                                       bench.Pacer(2.5, c, c.sleep), 2)
    assert not reply.ok and refused == 2 and be.calls == 3
    be = ScriptBackend([RawReply(False, error='HTTP 504 openai_timeout')])
    reply, refused = bench.query_paced(be, b'', 'p', 5.0,
                                       bench.Pacer(2.5, c, c.sleep))
    assert refused == 0 and be.calls == 1
    be = ScriptBackend([RawReply(False, error='HTTP 429 x',
                                 retry_after_s=7.0), RawReply(True)])
    c.slept.clear()
    bench.query_paced(be, b'', 'p', 5.0, bench.Pacer(2.5, c, c.sleep))
    assert 7.0 in c.slept
