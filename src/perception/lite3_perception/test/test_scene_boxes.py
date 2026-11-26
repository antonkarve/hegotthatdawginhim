"""Tests for core/scene_boxes.py (VLM boxes placed by lidar, experiment)."""

import json

from lite3_perception.core import scene_boxes as sb

SCENES = ('kitchen', 'market')
OBJECTS = ('food', 'utensils')
HAZARDS = ('flammable',)
LABELS = OBJECTS + HAZARDS + (sb.PERSON, sb.PROP)


def test_prompt_carries_the_vocabularies():
    """Vocabularies are filled into the prompt."""
    p = sb.build_box_prompt(SCENES, OBJECTS, HAZARDS)
    assert 'kitchen, market' in p and 'food, utensils' in p


def test_parse_items_to_pixels_and_drops_bad_ones():
    """0-1000 boxes become pixel boxes; unknown labels and bad boxes drop."""
    text = json.dumps({'items': [
        {'label': 'food', 'scene_type': 'kitchen',
         'box_2d': [500, 0, 1000, 500]},
        {'label': 'sofa', 'scene_type': 'kitchen', 'box_2d': [0, 0, 10, 10]},
        {'label': sb.PROP, 'scene_type': 'garden', 'box_2d': [0, 0, 500, 500]},
        {'label': 'food', 'scene_type': 'kitchen', 'box_2d': [1, 2]},
    ]})
    items = sb.parse_items(text, 640, 480, LABELS, SCENES)
    assert len(items) == 2
    a, b = items
    assert (a.cx, a.cy, a.w, a.h) == (160.0, 360.0, 320.0, 240.0)
    assert b.label == sb.PROP and b.scene_type == sb.NONE
    assert sb.parse_items('not json', 640, 480, LABELS, SCENES) == []


def test_parse_items_unwraps_a_fence_and_skips_odd_boxes():
    """A fenced reply parses; a box_2d that is not a list is skipped."""
    text = '```json\n' + json.dumps({'items': [
        {'label': 'food', 'scene_type': 'kitchen', 'box_2d': 7},
        {'label': 'food', 'scene_type': 'kitchen',
         'box_2d': [0, 0, 500, 500]}]}) + '\n```'
    items = sb.parse_items(text, 100, 100, LABELS, SCENES)
    assert [(i.cx, i.cy) for i in items] == [(25.0, 25.0)]
    assert sb.parse_items(None, 100, 100, LABELS, SCENES) == []


def test_class_name_round_trip():
    """The detection class carries label and scene."""
    it = sb.Item('food', 'kitchen', 1, 2, 3, 4)
    assert sb.split_class(sb.class_name(it)) == ('food', 'kitchen')
    assert sb.split_class('survivor') is None


def test_accumulate_counts_once_per_frame_and_leading():
    """Three props in one frame are one vote; ties lead nothing."""
    ev = sb.accumulate([
        ('f1', (0, 1), 'kitchen', ['food']),
        ('f1', (0, 1), 'kitchen', ['food', 'utensils']),
        ('f2', (0, 1), 'kitchen', []),
        ('f2', (0, 1), 'market', []),
        ('f3', (2, 2), 'market', []),
        ('f4', (2, 2), 'kitchen', []),
        ('f5', (3, 3), 'none', []),
    ])
    assert ev[(0, 1)].scenes == {'kitchen': 2, 'market': 1}
    assert ev[(0, 1)].labels == {'food': 1, 'utensils': 1}
    assert ev[(0, 1)].leading() == 'kitchen'
    assert ev[(0, 1)].leading(min_frames=3) == ''
    assert ev[(2, 2)].leading() == ''
    assert ev[(3, 3)].leading() == ''


def _ev(**scenes):
    from collections import Counter
    ev = sb.CellEvidence()
    ev.scenes = Counter(scenes)
    return ev


def test_unique_lead_keeps_only_the_strongest_cell_per_scene():
    evidence = {(0, 0): _ev(kitchen=25), (1, 0): _ev(kitchen=8, market=3),
                (2, 0): _ev(clinic=4)}
    assert sb.resolve(evidence, unique='off') == {
        (0, 0): 'kitchen', (1, 0): 'kitchen', (2, 0): 'clinic'}
    assert sb.resolve(evidence, unique='lead') == {
        (0, 0): 'kitchen', (2, 0): 'clinic'}


def test_unique_greedy_gives_a_beaten_cell_its_next_scene():
    evidence = {(0, 0): _ev(kitchen=25), (1, 0): _ev(kitchen=8, market=3)}
    assert sb.resolve(evidence, unique='greedy') == {
        (0, 0): 'kitchen', (1, 0): 'market'}
    assert sb.resolve(evidence, min_frames=4, unique='greedy') == {
        (0, 0): 'kitchen'}


def test_unique_greedy_drops_a_tied_scene():
    evidence = {(0, 0): _ev(kitchen=5), (1, 0): _ev(kitchen=5)}
    assert sb.resolve(evidence, unique='greedy') == {}


def test_unique_greedy_tie_keeps_the_previous_holder():
    evidence = {(0, 0): _ev(kitchen=5), (1, 0): _ev(kitchen=5)}
    assert sb.resolve(evidence, unique='greedy',
                      keep={(1, 0): 'kitchen'}) == {(1, 0): 'kitchen'}
