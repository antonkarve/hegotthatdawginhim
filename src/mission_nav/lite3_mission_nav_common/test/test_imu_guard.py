"""IMU orientation guard and the held-condition check (imu_guard.py)."""

import math

from lite3_mission_nav_common.imu_guard import angle_between, HeldOver, ImuGuard


def yaw_q(yaw):
    """Quaternion (x, y, z, w) for a yaw angle."""
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def pitch_q(pitch):
    """Quaternion (x, y, z, w) for a pitch angle."""
    return (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))


def guard():
    return ImuGuard(norm_tol=0.05, max_rate_rps=6.0, max_gap_s=0.5,
                    confirm_samples=3)


def test_angle_between():
    assert abs(angle_between(yaw_q(0.0), yaw_q(0.5)) - 0.5) < 1e-9
    # q and -q are the same rotation
    q = yaw_q(1.0)
    assert angle_between(q, tuple(-v for v in q)) < 1e-6


def test_smooth_samples_pass():
    g = guard()
    for k in range(100):
        assert g.accept(k * 0.01, yaw_q(0.4 * k * 0.01))
    assert g.rejected == 0


def test_not_a_rotation_is_dropped():
    g = guard()
    assert g.accept(0.0, yaw_q(0.0))
    assert not g.accept(0.01, (0.0, 0.0, 0.0, 0.0))
    assert not g.accept(0.02, (float('nan'), 0.0, 0.0, 1.0))
    assert not g.accept(0.03, (0.3, 0.3, 0.3, 1.2))     # norm 1.38
    assert g.accept(0.04, yaw_q(0.0))
    assert g.rejected == 3


def test_single_spike_is_dropped():
    g = guard()
    for k in range(10):
        g.accept(k * 0.01, pitch_q(0.1))
    assert not g.accept(0.10, pitch_q(1.2))             # 63 deg in 10 ms
    assert g.accept(0.11, pitch_q(0.1))
    assert g.rejected == 1


def test_real_fast_change_is_confirmed():
    # The body really pitches by 0.6 rad in one step and stays there.
    g = guard()
    for k in range(10):
        g.accept(k * 0.01, pitch_q(0.0))
    got = [g.accept(0.1 + k * 0.01, pitch_q(0.6)) for k in range(4)]
    assert got == [False, False, True, True]


def test_after_a_gap_anything_valid_is_taken():
    g = guard()
    g.accept(0.0, yaw_q(0.0))
    assert g.accept(1.0, yaw_q(2.0))


def test_held_over():
    h = HeldOver(0.2)
    assert not h.update(0.0, True)
    assert not h.update(0.15, True)
    assert h.update(0.2, True)
    assert not h.update(0.25, False)
    assert not h.update(0.3, True)
    assert h.update(0.5, True)
    h.reset()
    assert not h.update(0.6, True)
