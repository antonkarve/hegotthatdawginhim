"""P2 G6: detection persistence and association."""

import pytest

from lite3_perception.core.geometry import Box
from lite3_perception.core.tracking import iou, Tracker


def _tracker():
    return Tracker(iou_threshold=0.3, persist_frames=3, persist_window_s=2.0,
                   max_age_s=2.0)


A = Box(100, 100, 40, 80)
A_MOVED = Box(106, 102, 40, 80)
B = Box(400, 100, 40, 80)


def test_iou():
    assert iou(A, A) == pytest.approx(1.0)
    assert iou(A, B) == 0.0
    half = Box(120, 100, 40, 80)
    assert iou(A, half) == pytest.approx(1 / 3)


def test_persistent_after_three_frames_within_window():
    tr = _tracker()
    out = [tr.update(t, [('survivor', A)])[0] for t in (0.0, 0.3, 0.6)]
    assert [o.persistent for o in out] == [False, False, True]
    assert len({o.track_id for o in out}) == 1


def test_frames_spread_beyond_window_are_not_persistent():
    tr = Tracker(0.3, 3, 2.0, max_age_s=5.0)
    out = [tr.update(t, [('survivor', A)])[0] for t in (0.0, 1.5, 3.0, 4.5)]
    assert [o.persistent for o in out] == [False, False, False, False]
    out = tr.update(4.8, [('survivor', A)])[0]
    assert out.persistent


def test_moving_box_keeps_its_track():
    tr = _tracker()
    first = tr.update(0.0, [('survivor', A)])[0]
    second = tr.update(0.1, [('survivor', A_MOVED)])[0]
    assert first.track_id == second.track_id


def test_two_objects_and_classes_kept_apart():
    tr = _tracker()
    out = tr.update(0.0, [('survivor', A), ('survivor', B), ('stairs', A)])
    assert len({o.track_id for o in out}) == 3
    again = tr.update(0.1, [('stairs', A), ('survivor', B), ('survivor', A)])
    assert [o.track_id for o in again] == [out[2].track_id, out[1].track_id,
                                           out[0].track_id]


def test_lost_track_expires_and_gets_new_id():
    tr = _tracker()
    first = tr.update(0.0, [('survivor', A)])[0]
    later = tr.update(2.5, [('survivor', A)])[0]
    assert later.track_id != first.track_id
    assert len(tr.tracks) == 1


def test_backwards_stamp_resets_tracks():
    tr = _tracker()
    first = tr.update(100.0, [('survivor', A)])[0]
    after = tr.update(1.0, [('survivor', A)])[0]
    assert after.track_id != first.track_id
    assert len(tr.tracks) == 1


def test_empty_frames():
    tr = _tracker()
    assert tr.update(0.0, []) == []
    tr.update(0.1, [('survivor', A)])
    assert tr.update(0.2, []) == []
    assert len(tr.tracks) == 1
