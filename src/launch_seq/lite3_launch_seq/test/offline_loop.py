"""
Closed loop without ROS (plan P2, T4); not a test itself.

Real detector and aligner, simulated world and robot, stepped in simulated
time.

Timing mirrors align_node: camera 15 Hz; detection 10 Hz on the newest frame,
its result available 30 ms later; control 20 Hz. An observation carries the
time its frame was taken, as the node's carries the frame's receive time.
"""

import math
from typing import Dict, Tuple

from lite3_launch_seq.core import aligner as al
from lite3_launch_seq.core import balloon
from lite3_launch_seq.core.heading import OrientationHeading
import sim_robot

_WORLDS: Dict[Tuple[float, float], sim_robot.World] = {}

ALIGNER_KEYS = ('kp', 'max_w', 'min_w', 'tolerance_px', 'hold_s',
                'detection_timeout_s', 'min_confidence', 'max_align_s',
                'max_yaw_deg', 'yaw_margin_deg', 'zero_burst_s', 'near_px',
                'pulse_w', 'pulse_gain', 'pulse_max_s', 'settle_s')


def aligner_params(cfg: dict, **over) -> al.AlignerParams:
    """Aligner parameters from config, with overrides."""
    kw = {k: cfg[k] for k in ALIGNER_KEYS}
    kw['fx_px'] = cfg['camera_fx_px']
    kw.update(over)
    return al.AlignerParams(**kw)


def detector_params(cfg: dict) -> balloon.BalloonParams:
    """Colour detector parameters from config."""
    b = dict(cfg['balloon'])
    return balloon.BalloonParams.from_flat(b.pop('hue_ranges'), **b)


def run(cfg: dict, bearing_deg: float, delay: float = 0.15,
        min_rate: float = 0.05, gyro_bias: float = 0.0,
        radius: float = 20.0, duration: float = 20.0,
        **aligner_over) -> Tuple[str, float, float]:
    """
    Align on a ball at bearing_deg (left positive) from yaw 0.

    Return (status name, time of the result, true error px of the ball from
    the image centre at that time). Status TIMEOUT if neither ALIGNED nor
    FAILED within duration.
    """
    a = al.Aligner(aligner_params(cfg, **aligner_over))
    bp = detector_params(cfg)
    key = (radius, bearing_deg)
    if key not in _WORLDS:
        _WORLDS[key] = sim_robot.World(radius, bearing_deg)
    world = _WORLDS[key]
    dyn = sim_robot.Dynamics(delay, min_rate, gyro_bias)
    head = OrientationHeading()     # the shipped heading_source
    dt = 0.01
    t = 0.0
    frame = None
    previous = None
    pending = []
    obs = None
    next_cam = next_det = next_ctl = 0.0
    while t < duration:
        dyn.step(t, dt)
        head.add(0.0, 0.0, math.sin(dyn.yaw / 2.0), math.cos(dyn.yaw / 2.0))
        if t >= next_cam:
            frame = (t, world.view(dyn.yaw))
            next_cam += 1.0 / 15.0
        if t >= next_det and frame is not None:
            taken, img = frame
            det = balloon.detect(img, bp, previous)
            previous = None if det is None else (det.cx, det.cy)
            if det is not None:
                pending.append((t + 0.03, taken, det))
            next_det += 0.1
        while pending and pending[0][0] <= t:
            _, taken, det = pending.pop(0)
            obs = al.Observation(received_s=taken,
                                 error_px=det.cx - sim_robot.W / 2.0,
                                 confidence=det.confidence,
                                 image_width=sim_robot.W)
        if t >= next_ctl:
            yaw = head.yaw if head.yaw is not None else 0.0
            out = a.step(t, True, obs, yaw)
            if out.publish_cmd:
                dyn.command(t, out.angular_z)
            if out.status in (al.ALIGNED, al.FAILED):
                return (al.STATUS_NAMES[out.status], t,
                        world.ball_x_in_view(dyn.yaw) - sim_robot.W / 2.0)
            next_ctl += 0.05
        t += dt
    return 'TIMEOUT', duration, \
        world.ball_x_in_view(dyn.yaw) - sim_robot.W / 2.0


def gyro_rad(deg_per_s: float) -> float:
    """Convert a gyro bias in deg/s to rad/s."""
    return math.radians(deg_per_s)
