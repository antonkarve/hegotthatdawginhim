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
