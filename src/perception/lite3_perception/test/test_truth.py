"""Tests for core/truth.py: CSV conversion, validation, arena, checks."""

import math

import numpy as np
import pytest

from lite3_perception.core.competition import Vocab
from lite3_perception.core.projection import make_transform
from lite3_perception.core.truth import (
    arena_block, arena_from_poses, consistency, csv_to_truth, parse_truth,
    TruthError, _parse_arena)

VOCAB = Vocab(task_types=('object', 'hazard', 'survivor', 'qr'),
              scene_types=('kitchen', 'market'),
              object_labels=('food', 'medical_kit'),
              hazard_labels=('flammable',))


def item(**kw):
    row = dict.fromkeys(('id', 'kind', 'cell_i', 'cell_j', 'x_m', 'y_m',
                         'wall', 'height_m', 'size_cm', 'label_or_text',
                         'scene', 'centre_blocked', 'notes'), '')
    row.update({k: str(v) for k, v in kw.items()})
    return row


def stop(**kw):
    row = dict.fromkeys(('t_start_s', 't_end_s', 'kind', 'cell_i', 'cell_j',
                         'x_m', 'y_m', 'cameras', 'in_view', 'size_cm',
                         'offset_m', 'notes'), '')
    row.update({k: str(v) for k, v in kw.items()})
    return row


ITEMS = [
    item(id='EXAMPLE-p9', kind='print', cell_i=5, cell_j=5),
    item(id='s1', kind='scene', cell_i=0, cell_j=1, scene='market',
         centre_blocked='partial'),
    item(id='p1', kind='survivor', cell_i=0, cell_j=1, x_m=0, y_m=1.5,
         wall='+y', height_m=0.2, centre_blocked='partial'),
    item(id='q1', kind='qr', cell_i=0, cell_j=1, x_m=0.3, y_m=1.5,
         wall='+y', size_cm=10, label_or_text='Go to the market'),
    item(id='o1', kind='object', cell_i=0, cell_j=1, label_or_text='food'),
    item(id='b1', kind='obstacle', cell_i=1, cell_j=0, notes='slots'),
    item(id='st', kind='stairs', cell_i=0, cell_j=2),
    item(id='a1', kind='person_area', cell_i=-1, cell_j=0),
]
STOPS = [
    stop(t_start_s=0, t_end_s=20, kind='start', cell_i=0, cell_j=0,
         x_m=0, y_m=0, cameras='front', in_view='b1@front'),
    stop(t_start_s=30, t_end_s=36, kind='survivor; qr; people', cell_i=0,
         cell_j=1, x_m=0.7, y_m=1.02, cameras='left; front',
         in_view='p1@left:1.5; q1@left; a1@front'),
    stop(t_start_s=40, t_end_s=45, kind='scene_pass', cell_i=0, cell_j=1,
         notes='EXAMPLE (delete)'),
]


def truth_data():
    return csv_to_truth(ITEMS, STOPS, 'walk_x', 'A')


def test_csv_to_truth_lists_and_cells():
    data = truth_data()
    cells = {tuple(c['cell']): c for c in data['cells']}
    assert set(cells) == {(0, 1)}       # example dropped; obstacle no cell
    market = cells[(0, 1)]
    assert market['scene'] == 'market' and market['objects'] == ['food']
    assert market['survivors'] == 1 and market['qr'] == ['Go to the market']
    assert market['centre_blocked'] == 'partial'
    assert [p['id'] for p in data['prints']] == ['p1']
    assert data['obstacles'][0] == {'id': 'b1', 'cell': [1, 0],
                                    'label': 'slots'}
    assert data['features'][0]['kind'] == 'stairs'
    assert len(data['stops']) == 2
    seen = data['stops'][1]['in_view']
    assert seen[0] == {'id': 'p1', 'camera': 'left', 'distance_m': 1.5}
    assert seen[1]['distance_m'] is None


def test_parse_truth_and_accessors():
    data = truth_data()
    data['pose_valid_s'] = [0.0, 32.0]
    truth = parse_truth(data, VOCAB)
    assert [s.t for s in truth.stops_of('survivor')] == [(30.0, 36.0)]
    assert truth.items['q1']['list'] == 'qr_codes'
    assert truth.items['s1']['list'] == 'cells'
    assert truth.pose_valid(10.0) and not truth.pose_valid(40.0)


def test_consistency_flags_position_outside_cell():
    truth = parse_truth(truth_data(), VOCAB)
    problems = consistency(truth, 1.02)
    assert len(problems) == 1 and 'stop at 30 s' in problems[0]


@pytest.mark.parametrize('change, message', [
    (lambda d: d['cells'][0].update(scene='zoo'), 'scene'),
    (lambda d: d['cells'][0].update(objects=['gold']), 'objects'),
    (lambda d: d['stops'][1]['in_view'].append(
        {'id': 'zz', 'camera': 'left'}), 'unknown item'),
    (lambda d: d['stops'][1]['in_view'].append(
        {'id': 'p1', 'camera': 'top'}), 'camera'),
    (lambda d: d['stops'].reverse(), 'time order'),
    (lambda d: d['stops'][0].update(kinds=['dance']), 'kinds'),
    (lambda d: d['prints'][0].update(wall='up'), 'wall'),
    (lambda d: d['prints'].append(dict(d['prints'][0])), 'used twice'),
    (lambda d: d.update(tasks={'M99': {'cell': [0, 1]}}), 'M99'),
])
def test_parse_truth_rejects(change, message):
    data = truth_data()
    change(data)
    with pytest.raises(TruthError, match=message):
        parse_truth(data, VOCAB, ['M01'])


def test_csv_rejects_bad_rows():
    with pytest.raises(TruthError, match='centre_blocked'):
        csv_to_truth([item(id='x', kind='scene', cell_i=0, cell_j=0,
                           scene='market', centre_blocked='maybe')], [],
                     'b', 'A')
    with pytest.raises(TruthError, match='disagrees'):
        csv_to_truth([item(id='x', kind='scene', cell_i=0, cell_j=0,
                           scene='market', centre_blocked='yes'),
                      item(id='y', kind='print', cell_i=0, cell_j=0,
                           centre_blocked='no')], [], 'b', 'A')
    with pytest.raises(TruthError, match='integer'):
        csv_to_truth([item(id='x', kind='print', cell_i=0.5, cell_j=0)],
                     [], 'b', 'A')
    with pytest.raises(TruthError, match='kind'):
        csv_to_truth([item(id='x', kind='robot', cell_i=0, cell_j=0)],
                     [], 'b', 'A')


def test_arena_from_poses_median_and_round_trip():
    yaw = math.radians(10)
    q = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
    poses = [make_transform([2.0, 0.5, 0.40], q)] * 5
    poses.append(make_transform([9.0, 9.0, 0.40], q))     # one outlier
    arena = arena_from_poses(poses, 0.34)
    assert np.allclose(arena[:3, 3], [2.0, 0.5, 0.06])
    block = arena_block(arena, 'test')
    assert block['yaw_deg'] == pytest.approx(10.0)
    assert np.allclose(_parse_arena({'xyz': block['xyz'],
                                     'yaw_deg': block['yaw_deg']}),
                       arena, atol=1e-4)
    with pytest.raises(TruthError):
        arena_from_poses([], 0.34)


def test_tasks_from_csv_and_validation():
    from lite3_perception.core.truth import tasks_from_csv
    rows = [{'task_id': 'M04', 'cell_i': '', 'cell_j': '', 'scene': '',
             'label': '', 'message': 'Hi there.'},
            {'task_id': 'M05', 'cell_i': '0', 'cell_j': '1',
             'scene': 'market', 'label': '', 'message': ''}]
    tasks = tasks_from_csv(rows)
    assert tasks == {'M04': {'message': 'Hi there.'},
                     'M05': {'cell': [0, 1], 'scene': 'market'}}
    data = truth_data()
    data['tasks'] = tasks
    t = parse_truth(data, VOCAB, ['M04', 'M05'])
    assert t.tasks['M05']['cell'] == (0, 1)
    data['tasks'] = {'M05': {'scene': 'zoo'}}
    with pytest.raises(TruthError, match='scene'):
        parse_truth(data, VOCAB, ['M05'])


def test_stop_mission_state():
    rows = [stop(t_start_s=0, t_end_s=5, kind='stairs', cell_i=0, cell_j=2,
                 mission_state='on_stairs')]
    data = csv_to_truth(ITEMS, rows, 'b', 'A')
    assert data['stops'][0]['mission_state'] == 'ON_STAIRS'
    assert parse_truth(data, VOCAB).stops[0].mission_state == 'ON_STAIRS'
    data['stops'][0]['mission_state'] = 'FLYING'
    with pytest.raises(TruthError, match='mission_state'):
        parse_truth(data, VOCAB)


def test_shift_rows_moves_cells_and_positions_into_arena():
    from lite3_perception.core.truth import shift_rows
    rows = [{'id': 'p1', 'cell_i': '0', 'cell_j': '0', 'x_m': '0.25',
             'y_m': '-0.5', 'height_m': '0.35'},
            {'id': 's1', 'cell_i': '2', 'cell_j': '1', 'x_m': '', 'y_m': ''},
            {'task_id': 'M04', 'cell_i': '', 'cell_j': ''}]
    out = shift_rows(rows, (0, 1), 1.02)
    assert (out[0]['cell_i'], out[0]['cell_j']) == ('0', '-1')
    assert float(out[0]['x_m']) == pytest.approx(0.25)
    assert float(out[0]['y_m']) == pytest.approx(-1.52)
    assert out[0]['height_m'] == '0.35'
    assert (out[1]['cell_i'], out[1]['cell_j'], out[1]['y_m']) == \
        ('2', '0', '')
    assert out[2]['cell_i'] == ''
    assert rows[0]['cell_j'] == '0'          # input left untouched
    data = csv_to_truth([dict(out[0], kind='print', wall='-y')], [],
                        'b', 'A')
    assert data['prints'][0]['cell'] == [0, -1]


def test_objects_and_hazards_are_items_stops_can_reference():
    items = [item(id='s1', kind='scene', cell_i=0, cell_j=1,
                  scene='market'),
             item(id='h1', kind='hazard', cell_i=0, cell_j=1,
                  label_or_text='flammable', height_m=0.35),
             item(id='f1', kind='object', cell_i=0, cell_j=1,
                  label_or_text='food')]
    rows = [stop(t_start_s=0, t_end_s=5, kind='scene_pass', cell_i=0,
                 cell_j=1, cameras='front', in_view='h1@front; f1@front')]
    data = csv_to_truth(items, rows, 'b', 'A')
    assert data['cells'][0]['hazards'] == ['flammable']
    assert data['scene_items'] == [
        {'id': 'h1', 'cell': [0, 1], 'kind': 'hazard', 'label': 'flammable',
         'height_m': 0.35},
        {'id': 'f1', 'cell': [0, 1], 'kind': 'object', 'label': 'food'}]
    t = parse_truth(data, VOCAB)
    assert t.items['h1']['list'] == 'scene_items'
    assert [s.id for s in t.stops[0].in_view] == ['h1', 'f1']
    data['scene_items'][0]['label'] = 'food'
    with pytest.raises(TruthError, match='label'):
        parse_truth(data, VOCAB)
