"""P2 G6: lidar scan buffer."""

import numpy as np

from lite3_perception.core.cloud import CloudBuffer


def _scan(value, n=4):
    return np.full((n, 3), value, dtype=np.float32)


def test_window_selects_scans_around_image_stamp():
    buf = CloudBuffer(max_age_s=1.0)
    for i, t in enumerate([10.0, 10.1, 10.2, 10.3, 10.4]):
        buf.add(t, _scan(i))
    pts = buf.window(10.3, accumulation_s=0.25, lookahead_s=0.1)
    # Scans at 10.1, 10.2, 10.3 and 10.4 (lookahead).
    assert sorted(set(pts[:, 0].tolist())) == [1.0, 2.0, 3.0, 4.0]
    assert pts.dtype == np.float32


def test_old_scans_are_evicted():
    buf = CloudBuffer(max_age_s=0.5)
    for t in [1.0, 1.2, 1.4, 1.6, 1.8]:
        buf.add(t, _scan(t))
    assert len(buf) == 3
    assert buf.window(1.0, 0.3, 0.1).shape == (0, 3)
    assert buf.newest_stamp() == 1.8


def test_backwards_stamp_resets():
    buf = CloudBuffer(max_age_s=5.0)
    buf.add(100.0, _scan(1))
    buf.add(100.1, _scan(2))
    buf.add(3.0, _scan(3))
    assert len(buf) == 1
    assert buf.window(3.0, 0.3, 0.1)[:, 0].tolist() == [3.0] * 4


def test_empty_buffer():
    buf = CloudBuffer(max_age_s=1.0)
    assert buf.window(1.0, 0.3, 0.1).shape == (0, 3)
    assert buf.newest_stamp() == float('-inf')
    buf.add(1.0, _scan(1))
    buf.clear()
    assert len(buf) == 0
