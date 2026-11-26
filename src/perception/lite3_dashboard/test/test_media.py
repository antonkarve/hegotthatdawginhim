"""Stage 3 core: camera feed, scene queries, QR log and topic statistics."""

import pytest

from lite3_dashboard.core.media import CameraFeed, ScenesAndQr, TopicStats


def test_camera_feed_selection_and_rate():
    f = CameraFeed(window_s=10.0)
    f.on_frame('front', b'x' * 1024, 1.0, 100.0)
    assert f.latest() is None                  # off: frames ignored
    f.select('front')
    for k in range(10):
        f.on_frame('front', b'x' * 2048, k, 100.0 + k)
    f.on_frame('left', b'y', 0.0, 110.0)       # not the selected camera
    fr = f.latest()
    assert fr.camera == 'front' and fr.seq == 10 and len(fr.jpeg) == 2048
    fps, kbs = f.rate(109.5)
    assert fps == pytest.approx(1.0) and kbs == pytest.approx(2.0)
    assert f.rate(130.0) == (0.0, 0.0)         # window passed
    f.select('left')
    assert f.latest() is None and f.camera == 'left'
    f.select(None)
    assert f.camera is None


def test_scenes_results_attach_and_keep():
    s = ScenesAndQr(keep_queries=2)
    s.on_result(5, {'backend': 'cloud', 'success': True})    # answer first
    s.on_request(5, (2, 0), ['front', 'left'], b'jpeg5', 10.0)
    s.on_result(5, {'backend': 'course', 'success': False, 'error': 'timeout'})
    q = s.queries()[0]
    assert q.request_id == 5 and q.cell == (2, 0)
    assert [r['backend'] for r in q.results] == ['cloud', 'course']
    s.on_request(6, (1, 1), ['right'], b'jpeg6', 11.0)
    s.on_request(7, (3, 0), ['front'], b'jpeg7', 12.0)
    assert [q.request_id for q in s.queries()] == [7, 6]     # newest first, 2 kept
    s.on_result(99, {'backend': 'x'})                        # unknown: kept as orphan
    assert len(s.queries()) == 2


def test_orphans_are_bounded():
    s = ScenesAndQr()
    for k in range(200):
        s.on_result(1000 + k, {'backend': 'course'})
    assert len(s._orphans) <= 50


def test_qr_log_flags_stray():
    s = ScenesAndQr(stray_qr=['J'])
    s.on_qr('left', 'J', 1.0)
    s.on_qr('front', 'Second survivor is trapped in the clinic', 2.0)
    log = s.qr_log()
    assert [q.text for q in log] == ['Second survivor is trapped in the clinic', 'J']
    assert [q.stray for q in log] == [False, True]


def test_topic_stats():
    t = TopicStats(window_s=10.0)
    t.register('/never')
    for k in range(20):
        t.on_message('/img', 100.0 + k * 0.5, size=10240)
        t.on_message('/small', 100.0 + k * 0.5)
    rows = {r.topic: r for r in t.rows(110.0)}
    assert rows['/never'].count == 0 and rows['/never'].age_s is None
    assert rows['/img'].rate_hz == pytest.approx(2.0)
    assert rows['/img'].kb_s == pytest.approx(20.0)
    assert rows['/small'].kb_s is None
    assert rows['/img'].age_s == pytest.approx(0.5)
    assert t.total_kb_s(110.0) == pytest.approx(20.0)


def _sighting(cls, cell=(3, 2), valid=True, score=0.8, reason='', t=10.0):
    from lite3_dashboard.core.media import Sighting
    return Sighting(t, 'left', cls, score, cell, None if cell is None else (3.0, 2.0),
                    2.5, valid, reason)


def test_survivor_log():
    from lite3_dashboard.core.media import SurvivorLog
    log = SurvivorLog(['survivor', 'printed_person'], keep=3)
    assert not log.on_detection(_sighting('qr_code'))           # not a survivor
    assert log.on_detection(_sighting('survivor', score=0.6))
    assert log.on_detection(_sighting('survivor', score=0.9, t=12.0))
    log.on_detection(_sighting('survivor', valid=False, reason='survivor top too high'))
    log.on_detection(_sighting('vlm:printed_person:none', cell=(0, 1), t=11.0))
    log.on_detection(_sighting('survivor', cell=None))           # no position: log only
    log.on_scene((0, 1), True, True, 13.0)
    log.on_scene((0, 1), True, False, 14.0)
    log.on_scene((0, 1), False, True, 15.0)                       # failed answer ignored
    log.on_scene((5, 5), True, False, 16.0)                       # "no" alone: no row
    cells = {c.cell: c for c in log.cells()}
    assert set(cells) == {(3, 2), (0, 1)}
    k = cells[(3, 2)]
    assert (k.detector_valid, k.detector_rejected, k.best_score) == (2, 1, 0.9)
    assert k.last_reject == 'survivor top too high' and k.last_seen == 12.0
    w = cells[(0, 1)]
    assert (w.vlm_boxes, w.scene_yes, w.scene_no, w.detector_valid) == (1, 1, 1, 0)
    # Strongest first; (3, 2) and (0, 1) tie at 2 pieces of evidence: by cell.
    assert [c.cell for c in log.cells()] == [(0, 1), (3, 2)]
    recent = log.recent()
    assert len(recent) == 3 and recent[0].cell is None            # keep=3, newest first
    assert [s.source for s in recent] == ['detector', 'vlm box', 'detector']
    log.on_detection(_sighting('survivor', score=0.7, t=20.0))
    assert [c.cell for c in log.cells()] == [(3, 2), (0, 1)]
    log.clear()                                     # a new run: cells changed frame
    assert log.cells() == [] and log.recent() == []


def test_scenes_and_qr_clear():
    s = ScenesAndQr()
    s.on_request(1, (0, 0), ['front'], b'', 1.0)
    s.on_result(2, {'backend': 'course'})
    s.on_qr('left', 'x', 1.0)
    s.clear()
    assert s.queries() == [] and s.qr_log() == []
    s.on_request(2, (0, 0), ['front'], b'', 2.0)
    assert s.queries()[0].results == []                   # the orphan went too
