"""P4 V1: VLM reply validation (core/validation.py) on fixture replies."""

import os

from lite3_perception.core.competition import load_competition
from lite3_perception.core.validation import unwrap_fence, validate_reply
import pytest

HERE = os.path.dirname(__file__)
VOCAB = load_competition(os.path.join(HERE, '..', 'config',
                                      'competition.yaml')).vocab
FIX = os.path.join(HERE, 'fixtures', 'vlm')


def _read(name):
    with open(os.path.join(FIX, name)) as f:
        return f.read()


def test_good_reply():
    reply, err, fenced = validate_reply(_read('good_course.txt'), VOCAB)
    assert err == '' and not fenced
    assert reply.scene_type == 'market'
    assert reply.object_labels == ('food', 'water')
    assert reply.printed_person_visible and reply.qr_visible
    assert reply.confidence == pytest.approx(0.82)


def test_fenced_reply_unwrapped_and_flagged():
    reply, err, fenced = validate_reply(_read('good_fenced.txt'), VOCAB)
    assert err == '' and fenced and reply.scene_type == 'none'


@pytest.mark.parametrize('name, fragment', [
    ('bad_scene.txt', 'scene_type'),
    ('bad_label.txt', 'object_labels'),
    ('bad_missing.txt', 'missing'),
    ('bad_confidence.txt', 'confidence'),
    ('bad_prose.txt', 'JSON'),
    ('bad_truncated.txt', 'JSON'),
])
def test_bad_fixture_replies(name, fragment):
    reply, err, _ = validate_reply(_read(name), VOCAB)
    assert reply is None and fragment in err


@pytest.mark.parametrize('text, fragment', [
    ('[]', 'object'),
    ('', 'JSON'),
    ('{"scene_type": "none", "object_labels": [], "hazard_labels": '
     '["fire"], "printed_person_visible": false, "qr_visible": false, '
     '"confidence": 0.5, "evidence": ""}', 'hazard_labels'),
    ('{"scene_type": "none", "object_labels": "food", "hazard_labels": [], '
     '"printed_person_visible": false, "qr_visible": false, '
     '"confidence": 0.5, "evidence": ""}', 'list'),
    ('{"scene_type": "none", "object_labels": [], "hazard_labels": [], '
     '"printed_person_visible": "no", "qr_visible": false, '
     '"confidence": 0.5, "evidence": ""}', 'true or false'),
    ('{"scene_type": "none", "object_labels": [], "hazard_labels": [], '
     '"printed_person_visible": false, "qr_visible": false, '
     '"confidence": true, "evidence": ""}', 'confidence'),
    ('{"scene_type": "none", "object_labels": [], "hazard_labels": [], '
     '"printed_person_visible": false, "qr_visible": false, '
     '"confidence": 0.5, "evidence": "", "room": "x"}', 'unknown'),
    ('{"scene_type": "none", "object_labels": [], "hazard_labels": [], '
     '"printed_person_visible": false, "qr_visible": false, '
     '"confidence": 0.5, "evidence": 3}', 'evidence'),
])
def test_malformed_inline(text, fragment):
    reply, err, _ = validate_reply(text, VOCAB)
    assert reply is None and fragment in err


def test_repeated_labels_kept_once_in_order():
    text = ('{"scene_type": "kitchen", "object_labels": ["food", "utensils",'
            ' "food"], "hazard_labels": [], "printed_person_visible": false,'
            ' "qr_visible": false, "confidence": 1, "evidence": "x"}')
    reply, err, _ = validate_reply(text, VOCAB)
    assert reply.object_labels == ('food', 'utensils')


def test_unwrap_only_one_full_fence():
    assert unwrap_fence('```\n{}\n```') == ('{}', True)
    assert unwrap_fence('text ```{}```') == ('text ```{}```', False)
