"""P6: pose-jump guard (core/pose_guard.py)."""

from lite3_perception.core.pose_guard import LOST, PoseGuard, REGAINED


def walk(guard, samples):
    return [guard.update(t, x, y) for t, x, y in samples]


def test_normal_walking_stays_trusted():
    g = PoseGuard(2.0, 0.4, 10.0)
    # 1.4 m/s at 5 Hz (the fastest seen on walk A), and a 0.25 m SLAM
    # correction in one step.
    events = walk(g, [(i * 0.2, i * 0.28, 0.0) for i in range(20)]
                  + [(4.0, 5.6, 0.25)])
    assert events == [None] * 21 and g.trusted


def test_jump_pauses_until_hold_passes_without_another():
    g = PoseGuard(2.0, 0.4, 10.0)
    assert walk(g, [(0.0, 0.0, 0.0), (0.2, 0.0, 0.0)]) == [None, None]
    assert g.update(0.4, 1.0, 0.0) == LOST          # 1 m in 0.2 s
    assert not g.trusted and g.last_jump[0] == 1.0
    assert g.update(5.0, 1.1, 0.0) is None
    assert g.update(6.0, 4.0, 0.0) is None          # another jump: hold restarts
    assert g.update(15.0, 4.1, 0.0) is None and not g.trusted
    assert g.update(16.0, 4.1, 0.0) == REGAINED
    assert g.trusted


def test_repeated_or_stale_stamps_are_ignored():
    g = PoseGuard(2.0, 0.4, 10.0)
    assert walk(g, [(1.0, 0.0, 0.0), (1.0, 5.0, 0.0), (0.5, 9.0, 0.0)]) \
        == [None, None, None]
    assert g.trusted
