"""Tests for core/bag_eval.py on synthetic located records."""

from lite3_perception.core.bag_eval import (
    people_outside, persistent_tracks, Record, survivor_cells)
from lite3_perception.core.truth import Seen, Stop, Truth

TRACKING = dict(iou_threshold=0.3, persist_frames=3, persist_window_s=2.0,
                max_age_s=2.0)
PITCH = 1.02


def rec(t, camera='left', xy=(1.5, 0.9), valid=True, box=(100, 100, 40, 80),
        range_m=0.8, positioned=True):
    return Record(t=t, camera=camera, class_name='survivor', box=box,
                  has_position=positioned, position=(xy[0], xy[1], 0.2),
                  camera_position=(1.0, 1.0, 0.4), range_m=range_m,
                  valid=valid, reject_reason='' if valid else 'too_high')


def truth(stops, distance=None):
    items = {
        'p1': {'list': 'prints', 'id': 'p1', 'cell': [1, 1]},
        'q1': {'list': 'qr_codes', 'id': 'q1', 'cell': [1, 1]},
    }
    return Truth(bag='b', layout='A', cells={}, items=items,
                 stops=tuple(stops), pose_valid_s=(0.0, 50.0))


def stop(t0, t1, kinds, seen):
    return Stop(t=(t0, t1), kinds=kinds, cell=(1, 1), xy=None,
                cameras=('left',), in_view=tuple(seen))


def frames(t0, t1, **kw):
    out, t = [], t0
    while t <= t1:
        out.append(rec(t, **kw))
        t += 0.3
    return out


def test_track_summary_cell_and_range():
    records = frames(9.0, 12.0)
    s = stop(10.0, 12.0, ('survivor',), [Seen('p1', 'left')])
    tracks = persistent_tracks(records, TRACKING, s, PITCH, 0.15, 0.3)
    assert len(tracks) == 1
    assert tracks[0].cell == (1, 1) and tracks[0].is_valid
    assert tracks[0].range_m == 0.8


def test_survivor_found_and_missed_and_pose_window():
    records = frames(9.0, 12.0) + frames(19.0, 22.0, camera='right')
    stops = [stop(10, 12, ('survivor',), [Seen('p1', 'left')]),
             stop(20, 22, ('survivor',), [Seen('p1', 'left')]),
             stop(60, 62, ('survivor',), [Seen('p1', 'left')])]
    results = survivor_cells(truth(stops), sorted(records, key=lambda r: r.t),
                             TRACKING, PITCH, 0.15, 0.3)
    assert [r.found for r in results] == [True, False]   # 60 s: no pose


def test_wrong_cell_is_not_found():
    records = frames(9.0, 12.0, xy=(2.0, 2.0))
    stops = [stop(10, 12, ('survivor',), [Seen('p1', 'left')])]
    results = survivor_cells(truth(stops), records, TRACKING, PITCH,
                             0.15, 0.3)
    assert not results[0].found


def test_people_false_track_missed_and_unchecked():
    records = frames(9.0, 12.0, range_m=2.5)                   # a print?
    records += frames(9.0, 12.0, camera='front', box=(300, 50, 40, 80))
    records += frames(9.0, 12.0, camera='front', box=(500, 50, 40, 80),
                      valid=False)
    records.sort(key=lambda r: r.t)
    s = stop(10, 12, ('people',), [Seen('p1', 'left', 1.0)])
    (r,) = people_outside(truth([s]), records, TRACKING, PITCH, 0.15, 0.3)
    # left track at 2.5 m does not match p1 at 1.0 m; the valid front track
    # matches nothing; the rejected one is fine.
    assert sorted(t.camera for t in r.false_tracks) == ['front', 'left']
    assert r.missed_prints == ['p1@left']
    s = stop(10, 12, ('people',), [Seen('p1', 'left')])
    (r,) = people_outside(truth([s]), records, TRACKING, PITCH, 0.15, 0.3)
    assert r.unchecked_prints == ['p1@left']
    assert [t.camera for t in r.false_tracks] == ['front']


def test_qr_stops_sightings_and_wrong_texts():
    from lite3_perception.core.bag_eval import QrRecord, qr_stops
    items = {'q1': {'list': 'qr_codes', 'id': 'q1', 'cell': [0, 1],
                    'text': 'J', 'size_cm': 10.0},
             'q2': {'list': 'qr_codes', 'id': 'q2', 'cell': [0, 1],
                    'text': 'In the market', 'size_cm': 15.0}}
    t = Truth(bag='b', layout='A', cells={}, items=items, stops=(
        Stop(t=(10, 12), kinds=('qr',), cell=(0, 1), xy=None,
             cameras=('left',), in_view=(Seen('q1', 'left'),
                                         Seen('q2', 'right'))),
        Stop(t=(20, 22), kinds=('qr',), cell=(0, 1), xy=None,
             cameras=('left',), in_view=(Seen('q1', 'left'),),
             offset_m=0.4)))
    recs = [QrRecord(11.0, 'left', 'J', (0, 0, 1, 1)),
            QrRecord(11.5, 'left', 'J', (0, 0, 1, 1)),
            QrRecord(11.6, 'right', 'In the', (0, 0, 1, 1)),
            QrRecord(30.0, 'front', 'J', (0, 0, 1, 1))]
    sightings, wrong = qr_stops(t, recs)
    by = {(s.code_id, s.stop_t): s for s in sightings}
    assert by[('q1', (10, 12))].decodes == 2 and by[('q1', (10, 12))].centre
    assert not by[('q2', (10, 12))].found
    assert by[('q2', (10, 12))].size_cm == 15.0
    assert not by[('q1', (20, 22))].centre
    assert dict(wrong) == {'In the': 1}
