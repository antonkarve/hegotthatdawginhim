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


def test_pinned_scans_outlive_the_short_buffer():
    """A box request pins its frame's scans until its late boxes arrive."""
    buf = CloudBuffer(max_age_s=1.0, pin_age_s=30.0)
    for i in range(10):                     # 10 Hz, t = 0.0 .. 0.9
        buf.add(i * 0.1, _scan(i))
    buf.pin(0.2, 0.45)                      # scans 0.2, 0.3, 0.4
    for i in range(10, 200):                # on to 19.9 s
        buf.add(i * 0.1, _scan(i))
    got = buf.window(0.4, 0.2, 0.05)
    assert sorted(set(got[:, 0].tolist())) == [2.0, 3.0, 4.0]
    assert len(buf) == 3 + 11               # pinned + the last 1 s
    assert buf.window(0.7, 0.05, 0.05).shape == (0, 3)   # not pinned


def test_pins_expire():
    buf = CloudBuffer(max_age_s=1.0, pin_age_s=5.0)
    buf.add(0.0, _scan(0))
    buf.pin(-0.1, 0.1)
    for i in range(1, 80):
        buf.add(i * 0.1, _scan(i))
    assert buf.window(0.0, 0.1, 0.1).shape == (0, 3)


def test_no_pins_without_pin_age():
    buf = CloudBuffer(max_age_s=1.0)
    buf.add(0.0, _scan(0))
    buf.pin(-0.1, 0.1)
    for i in range(1, 30):
        buf.add(i * 0.1, _scan(i))
    assert buf.window(0.0, 0.1, 0.1).shape == (0, 3)


def test_backwards_stamp_clears_pins_and_kept():
    buf = CloudBuffer(max_age_s=1.0, pin_age_s=30.0)
    buf.add(0.0, _scan(0))
    buf.pin(-0.1, 0.1)
    for i in range(1, 30):
        buf.add(i * 0.1, _scan(i))
    buf.add(0.5, _scan(9))                  # bag replay restarted
    assert len(buf) == 1 and buf.newest_stamp() == 0.5
