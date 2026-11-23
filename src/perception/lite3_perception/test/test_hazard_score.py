"""Tests for core/hazard_score.py."""

from lite3_perception.core.hazard_score import (
    parse_samples, Sample, score, totals)
import pytest

VOCAB = ('high_voltage', 'radioactive', 'chemical', 'biological',
         'flammable')


def test_score_required_optional_and_false_alarms():
    s = Sample('h1', 10.0, 'left', ('high_voltage', 'radioactive'),
               ('flammable',), 'edge')
    r = score(s, ['radioactive', 'flammable', 'chemical'])
    assert r.found == ('radioactive',)
    assert r.missed == ('high_voltage',)
    assert r.false == ('chemical',)
    assert not r.exact
    assert score(s, ['high_voltage', 'radioactive']).exact
    assert score(s, ['high_voltage', 'radioactive', 'flammable']).exact


def test_negative_sample_and_totals():
    neg = Sample('n1', 5.0, 'right', (), (), 'none')
    pos = Sample('c1', 16.0, 'right', ('biological',), (), 'clear')
    results = [(neg, score(neg, [])), (neg, score(neg, ['flammable'])),
               (pos, score(pos, ['biological']))]
    t = totals(results)
    assert t['none'].answers == 2 and t['none'].exact == 1
    assert t['none'].false_labels == {'flammable': 1}
    assert t['all'].required == 1 and t['all'].found == 1
    assert t['all'].false == 1 and t['all'].exact == 2


def test_parse_samples_rejects_unknown_labels():
    rows = [{'id': 'a', 't': 7, 'camera': 'right',
             'required': ['high_voltage'], 'optional': ['flammable'],
             'condition': 'far'}]
    (s,) = parse_samples(rows, VOCAB)
    assert s.required == ('high_voltage',) and s.condition == 'far'
    with pytest.raises(ValueError, match='corrosive'):
        parse_samples([dict(rows[0], required=['corrosive'])], VOCAB)
