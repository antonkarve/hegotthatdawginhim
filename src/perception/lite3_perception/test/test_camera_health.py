"""Lost-camera watch and fallback rates (spec 6.1, 6.3), no ROS."""

from lite3_perception.core.camera_health import fallback_rate, FrameWatch


def test_camera_lost_after_silence_and_back_on_a_frame():
    w = FrameWatch(['left', 'right'], lost_s=3.0, startup_s=20.0, start=0.0)
    w.seen('left', 1.0)
    w.seen('right', 1.0)
    assert w.lost(4.0) == frozenset()
    w.seen('right', 4.5)
    assert w.lost(4.1) == {'left'}
    w.seen('left', 5.0)
    assert w.lost(5.0) == frozenset()


def test_camera_that_never_sends_is_lost_after_startup():
    w = FrameWatch(['left', 'right'], lost_s=3.0, startup_s=20.0, start=0.0)
    w.seen('left', 1.0)
    w.seen('left', 19.0)
    assert w.lost(20.0) == frozenset()
    assert w.lost(20.1) == {'right'}


def test_unwatched_camera_ignored():
    w = FrameWatch(['left'], lost_s=3.0, startup_s=1.0, start=0.0)
    w.seen('front', 0.5)
    assert w.lost(2.0) == {'left'}


def test_fallback_rate_by_number_lost():
    assert fallback_rate(10.0, [13.0, 16.0], 0) == 10.0
    assert fallback_rate(10.0, [13.0, 16.0], 1) == 13.0
    assert fallback_rate(10.0, [13.0, 16.0], 2) == 16.0
    assert fallback_rate(10.0, [13.0, 16.0], 3) == 16.0
    assert fallback_rate(10.0, [], 2) == 10.0
