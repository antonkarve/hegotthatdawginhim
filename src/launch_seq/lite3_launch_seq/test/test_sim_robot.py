"""Plan P2, T2: the simulated robot's world and dynamics behave as a robot."""

import math

import pytest

from lite3_launch_seq.core import balloon
import sim_robot


def colour(cfg):
    """Colour detector parameters from the shipped config."""
    b = dict(cfg['balloon'])
    return balloon.BalloonParams.from_flat(b.pop('hue_ranges'), **b)


@pytest.mark.parametrize('radius', [14.0, 30.0])
def test_ball_centred_when_facing_it(cfg, radius):
    """Facing the ball: the detector finds it at the image centre."""
    w = sim_robot.World(radius, bearing_deg=25.0)
    det = balloon.detect(w.view(math.radians(25.0)), colour(cfg))
    assert det is not None
    assert abs(det.cx - 320) <= 3 and abs(det.radius - radius) <= 0.25 * radius


def test_ball_moves_the_right_way():
    """Ball to the right (negative bearing); turning clockwise centres it."""
    w = sim_robot.World(20.0, bearing_deg=-20.0)
    assert w.ball_x_in_view(0.0) > 320 + 150
    assert 320 < w.ball_x_in_view(math.radians(-10.0)) < w.ball_x_in_view(0.0)
    assert abs(w.ball_x_in_view(math.radians(-20.0)) - 320) < 1e-9


def test_rendered_ball_where_predicted(cfg):
    """The detector sees the ball where ball_x_in_view says, off centre too."""
    w = sim_robot.World(20.0, bearing_deg=-20.0)
    for yaw_deg in (0.0, -10.0):
        img = w.view(math.radians(yaw_deg))
        assert img.shape == (480, 640, 3)
        det = balloon.detect(img, colour(cfg))
        assert det is not None
        assert abs(det.cx - w.ball_x_in_view(math.radians(yaw_deg))) <= 3


def test_hidden_ball(cfg):
    """With the ball hidden, nothing is detected."""
    w = sim_robot.World(20.0, bearing_deg=0.0, hide_ball=True)
    assert balloon.detect(w.view(0.0), colour(cfg)) is None


def test_dynamics_delay_and_min_rate():
    """Commands act after the delay; rates below min_rate are ignored."""
    d = sim_robot.Dynamics(delay_s=0.2, min_rate=0.05, gyro_bias=0.01)
    d.command(0.0, -0.3)
    t = 0.0
    for _ in range(10):         # 0.1 s: still within the delay
        t += 0.01
        d.step(t, 0.01)
    assert d.yaw == 0.0
    for _ in range(20):         # to 0.3 s
        t += 0.01
        d.step(t, 0.01)
    assert d.yaw < 0.0 and abs(d.gyro - (-0.3 + 0.01)) < 1e-9
    d.command(t, 0.04)
    yaw = d.yaw
    for _ in range(50):
        t += 0.01
        d.step(t, 0.01)
    assert abs(d.yaw - yaw - (-0.3 * 0.2)) < 0.01   # moved only until 0.04
    assert d.rate == 0.0
