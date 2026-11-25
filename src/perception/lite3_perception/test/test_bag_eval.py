"""Tests for core/bag_eval.py on synthetic located records."""

import math

from lite3_perception.core.bag_eval import (
    people_outside, people_sweep, persistent_tracks, Record, survivor_cells)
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


def test_people_sweep_matches_prints_and_lists_the_rest():
    t = truth([])
    t.items['p2'] = {'list': 'prints', 'id': 'p2', 'cell': [3, 0],
                     'xy': [3.3, 0.0]}
    records = (frames(1.0, 3.0)                                   # p1 cell
               + frames(1.0, 3.0, camera='right', xy=(3.2, 0.2))  # near p2
               + frames(5.0, 7.0, camera='front', xy=(-0.4, -0.5))
               + frames(5.0, 7.0, camera='right', positioned=False)
               + frames(5.0, 7.0, camera='left', valid=False))
    out = people_sweep(t, sorted(records, key=lambda r: r.t), TRACKING,
                       PITCH, 0.15, 0.3, 0.0, 10.0)
    accepted = [(s.camera, s.print_id) for s in out if s.accepted]
    assert accepted == [('left', 'p1'), ('right', 'p2'), ('front', None)]
    front = next(s for s in out if s.camera == 'front')
    assert front.cell == (0, 0) and front.t_first >= 5.0
    assert front.best is not None and front.robot_xy == (1.0, 1.0)
    assert not next(s for s in out if s.camera == 'right'
                    and s.t_first >= 5.0).accepted       # never positioned
    assert math.isnan(next(s for s in out if s.camera == 'left'
                           and s.t_first >= 5.0).range_m)


def test_people_sweep_window_and_match_distance():
    t = truth([])
    t.items['p1']['xy'] = [1.5, 0.9]
    records = sorted(frames(1.0, 3.0, xy=(1.5, 1.6))
                     + frames(20.0, 22.0, camera='front', xy=(4.0, 4.0)),
                     key=lambda r: r.t)
    out = people_sweep(t, records, TRACKING, PITCH, 0.15, 0.3, 0.0, 10.0)
    assert [s.camera for s in out] == ['left']           # 20 s: outside
    assert out[0].print_id is None                       # 0.7 m away
    out = people_sweep(t, records, TRACKING, PITCH, 0.15, 0.3, 0.0, 10.0,
                       match_m=0.8)
    assert out[0].print_id == 'p1'


def test_hint_check_features_pairs_and_false_hints():
    from lite3_perception.core.bag_eval import hint_check, HintRecord
    t = truth([])
    t.items.update({
        'st': {'list': 'features', 'id': 'st', 'cell': [4, 1],
               'kind': 'stairs'},
        'cu': {'list': 'features', 'id': 'cu', 'cell': [2, 0],
               'kind': 'curtain', 'wall': '+x'},
        'o1': {'list': 'features', 'id': 'o1', 'cell': [1, 0],
               'kind': 'terrain'}})
    hints = [HintRecord(1.0, 7, 'stairs', (4, 1), (4, 1), 0.8),
             HintRecord(2.0, 7, 'stairs', (4, 1), (4, 1), 0.9),
             HintRecord(3.0, 9, 'curtain', (2, 0), (3, 0), 0.7),
             HintRecord(4.0, 9, 'curtain', (3, 0), (2, 0), 0.7),
             HintRecord(5.0, 11, 'uneven_terrain', (1, 0), (1, 0), 0.6),
             HintRecord(6.0, 12, 'uneven_terrain', (1, 0), (1, 0), 0.6),
             HintRecord(7.0, 13, 'curtain', (2, 1), (3, 1), 0.6),
             HintRecord(60.0, 14, 'stairs', (9, 9), (9, 9), 0.6)]
    results, false = hint_check(t, hints)
    by = {r.feature_id: r for r in results}
    assert by['st'].ok and by['st'].hint_ids == (7,)
    assert by['cu'].ok and len(by['cu'].orders) == 2
    assert not by['o1'].ok and by['o1'].hint_ids == (11, 12)
    assert [h.hint_id for h in false] == [13]     # 60 s: outside the pose


def test_hint_check_slots_note_wants_a_slots_hint():
    """B5 (P8b): the slots cell is hinted as slots, not uneven_terrain."""
    from lite3_perception.core.bag_eval import hint_check, HintRecord
    t = truth([])
    t.items['o3'] = {'list': 'features', 'id': 'o3', 'cell': [2, 1],
                     'kind': 'terrain', 'note': 'slots'}
    results, false = hint_check(t, [
        HintRecord(1.0, 5, 'slots', (2, 1), (2, 1), 0.8)])
    assert results[0].kind == 'slots' and results[0].ok and not false
    results, false = hint_check(t, [
        HintRecord(1.0, 6, 'uneven_terrain', (2, 1), (2, 1), 0.8)])
    assert not results[0].ok and [h.hint_id for h in false] == [6]


def test_replay_cache_round_trip_with_hints(tmp_path):
    from lite3_perception.core.bag_eval import HintRecord, QrRecord
    from lite3_perception.replay import load_hints, load_replay, save_records
    path = str(tmp_path / 'cache')
    hint = HintRecord(1.0, 7, 'stairs', (4, 1), (4, 1), 0.8)
    qr = QrRecord(t=2.0, camera='left', text='x', box=(1.0, 2.0, 3.0, 4.0))
    save_records(path, frames(1.0, 1.5), [qr], [hint])
    located, qrs = load_replay(path)
    assert len(located) == 2 and qrs == [qr]
    assert load_hints(path) == [hint]


def _alternate(t0, t1, **kw):
    """Frames alternating between two kinds of detection on one track."""
    a, b = kw.pop('a'), kw.pop('b')
    out = []
    for i, r in enumerate(frames(t0, t1, **kw)):
        d = r.__dict__.copy()
        d.update(a if i % 2 == 0 else b)
        out.append(Record(**d))
    return out


def test_tracks_count_as_the_reporter_votes():
    # Owner decision 2026-11-24: a track counts if it has at least one
    # valid, positioned detection (a survivor vote), not by majority.
    s_people = stop(10, 12, ('people',), [])
    # Positioned detections all rejected, the majority valid but never
    # positioned: no vote (the old majority rule counted it).
    silent = [Record(**dict(rec.__dict__, valid=False,
                            reject_reason='seen through')) if i % 3 == 0
              else Record(**dict(rec.__dict__, has_position=False,
                                 range_m=math.nan))
              for i, rec in enumerate(frames(9.0, 12.0, camera='left'))]
    (r,) = people_outside(truth([s_people]), silent, TRACKING, PITCH,
                          0.15, 0.3)
    assert r.tracks and not r.tracks[0].is_valid and r.false_tracks == []
    # A person with a minority of valid positioned detections votes.
    minority = [rec if i % 4 == 0 else Record(**dict(
        rec.__dict__, valid=False, reject_reason='too_high'))
        for i, rec in enumerate(frames(9.0, 12.0, camera='front'))]
    (r,) = people_outside(truth([s_people]), minority, TRACKING, PITCH,
                          0.15, 0.3)
    assert r.tracks[0].votes >= 1 and len(r.false_tracks) == 1
    # A print with exactly half its detections cut off is found (H2).
    half = _alternate(9.0, 12.0, camera='left',
                      a={}, b={'valid': False, 'reject_reason': 'cut off'})
    s_print = stop(10, 12, ('survivor',), [Seen('p1', 'left')])
    (p,) = survivor_cells(truth([s_print]), half, TRACKING, PITCH, 0.15,
                          0.3)
    assert p.found


def test_simulate_hints_follows_the_reporter_path():
    """Persistent terrain detections give one hint; a one-off does not."""
    from lite3_perception.core.bag_eval import simulate_hints
    from lite3_perception.core.hints import HintTracker

    def det(t, cell_x, box_x=200.0):
        return Record(t=t, camera='front', class_name='uneven_terrain',
                      box=(box_x, 300.0, 80.0, 40.0), has_position=False,
                      position=(0.0, 0.0, 0.0),
                      camera_position=(0.0, 0.0, 0.5),
                      range_m=float('nan'), valid=True, score=0.8,
                      floor=(cell_x * 1.02, 0.0, 0.0))

    records = [det(0.1 * i, 1) for i in range(5)] + [det(3.0, 3, 600.0)]
    tracker = HintTracker(1.02, 3, 2.0, 2.0, 0.6, 0.15)
    hints = simulate_hints(records, tracker, 0.3, 3, 2.0, 2.0)
    assert hints and {(h.kind, h.near) for h in hints} == {
        ('uneven_terrain', (1, 0))}
    assert len({h.hint_id for h in hints}) == 1
