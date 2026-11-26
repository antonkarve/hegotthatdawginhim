"""
P2-A5: robustness sweep of the closed loop, no ROS (plan P2, T4).

The robot's delay, the smallest rate it follows and its gyro bias are not
known until the robot tests, and the ball's size in its camera is estimated.
Each case must align within 15 s with the ball within tolerance_px of the
centre, with the shipped config.
"""

import itertools

import pytest

import offline_loop

DELAYS = (0.1, 0.25, 0.4)              # s
MIN_RATES = (0.05, 0.10, 0.15)         # rad/s the robot ignores below
BIASES = (-0.5, 0.5)                   # deg/s
RADII = (14.0, 30.0)                   # px: robot estimate, phone clips
BEARINGS = (-30.0, 8.0, 30.0)          # deg, left positive


@pytest.mark.parametrize(
    'delay,min_rate,bias,radius',
    list(itertools.product(DELAYS, MIN_RATES, BIASES, RADII)))
def test_aligns_across_robot_unknowns(cfg, delay, min_rate, bias, radius):
    """Every case: ALIGNED within 15 s, true error within tolerance."""
    for bearing in BEARINGS:
        status, t, err = offline_loop.run(
            cfg, bearing, delay=delay, min_rate=min_rate,
            gyro_bias=offline_loop.gyro_rad(bias), radius=radius)
        case = (f'bearing {bearing}, delay {delay}, min_rate {min_rate}, '
                f'bias {bias}, radius {radius}')
        assert status == 'ALIGNED', f'{case}: {status} at {t:.1f} s'
        assert t <= 15.0, f'{case}: {t:.1f} s'
        assert abs(err) <= cfg['tolerance_px'], f'{case}: {err:.1f} px'


def test_proportional_law_alone_fails_a_slow_robot(cfg):
    """
    Show why the nudge exists: proportional control fails a slow robot.

    With its floor high enough for a robot that ignores slow rates (min_w,
    as shipped), a 0.4 s delay makes the proportional law alone overshoot.
    """
    results = [offline_loop.run(cfg, bearing, delay=0.4,
                                near_px=cfg['tolerance_px'])
               for bearing in BEARINGS]
    assert any(status != 'ALIGNED' or abs(err) > cfg['tolerance_px']
               for status, _, err in results), results
