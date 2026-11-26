"""Sphere detector (shape only, any colour) on synthetic images and a photo."""

import os
import time

import cv2
import numpy as np
import pytest

from lite3_launch_seq.core import sphere
import synth

FIXTURES = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        'fixtures')
FRACTIONS = [(0.5, 0.5), (0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
RADII = [12, 25, 60]
# The light inside changes colour; with it off the sphere is white and lit
# from above. A coloured sphere with its light off does not occur.
LOOKS = [(c, True) for c in synth.SPHERE_COLOURS] + [('white', False)]


def params(cfg) -> sphere.SphereParams:
    """Detector parameters from the shipped config."""
    p = sphere.SphereParams(**cfg['sphere'])
    p.validate()
    return p


def place(frac, radius):
    """Pixel centre for an image fraction, inset so sphere and stand fit."""
    m = radius + 4
    below = 2.6 * radius + 4
    return (round(m + frac[0] * (synth.W - 2 * m)),
            round(m + frac[1] * (synth.H - m - below)))


def test_config_selects_colour_blind_yolo(cfg):
    """The shipped config uses the colour-blind ball model (plan P1-Y, Y9)."""
    assert cfg['detector_backend'] == 'yolo'
    assert cfg['yolo']['model'] == 'ball_mc_y11n_416_openvino'


@pytest.mark.parametrize('look', LOOKS)
@pytest.mark.parametrize('radius', RADII)
@pytest.mark.parametrize('frac', FRACTIONS)
def test_detects_sphere(cfg, look, radius, frac):
    """Every colour, size and position: found, centre within 3 px."""
    colour, lit = look
    pos = place(frac, radius)
    img = synth.sphere_scene(pos, radius, colour, lit, seed=pos[0] + radius)
    det = sphere.detect(img, params(cfg))
    assert det is not None, f'missed {colour} lit={lit} r={radius} at {pos}'
    assert abs(det.cx - pos[0]) <= 3.0 and abs(det.cy - pos[1]) <= 3.0, \
        f'centre {det.cx:.1f},{det.cy:.1f} vs {pos}'
    assert abs(det.radius - radius) <= 3.0
    assert 0.5 <= det.confidence <= 1.0


def test_hall_photo(cfg):
    """
    Phone photo of the real sphere, unlit, in the hall (2026-11-26).

    Cropped to 4:3 and scaled to 640 x 480. Truth (285, 204), r 25 read off
    a zoomed grid. Not the robot camera: a regression check, not P1.
    """
    img = cv2.imread(os.path.join(FIXTURES, 'sphere_hall_640.jpg'))
    det = sphere.detect(img, params(cfg))
    assert det is not None
    assert abs(det.cx - 285) <= 3.0 and abs(det.cy - 204) <= 3.0
    assert abs(det.radius - 25) <= 3.0


def test_no_sphere(cfg):
    """Clutter alone gives nothing."""
    for seed in range(8):
        assert sphere.detect(synth.background(seed), params(cfg)) is None


@pytest.mark.parametrize('name', ['white square', 'red rectangle',
                                  'ring outline', 'arc', 'strip'])
def test_decoys_rejected(cfg, name):
    """Boxes, a drawn ring, an arc and a strip are not the sphere."""
    img = synth.background(1)
    if name == 'white square':
        cv2.rectangle(img, (200, 150), (300, 250), (230, 230, 230), -1)
    elif name == 'red rectangle':
        cv2.rectangle(img, (200, 150), (400, 260), (40, 40, 230), -1)
    elif name == 'ring outline':
        cv2.circle(img, (320, 240), 40, (230, 230, 230), 3, cv2.LINE_AA)
    elif name == 'arc':
        cv2.ellipse(img, (320, 240), (60, 60), 0, 200, 340, (230, 230, 230),
                    4, cv2.LINE_AA)
    else:
        cv2.rectangle(img, (50, 300), (600, 312), (230, 230, 230), -1)
    assert sphere.detect(img, params(cfg)) is None


def test_track_holds(cfg):
    """Two equal spheres: the one near the previous detection wins."""
    p = params(cfg)
    img = synth.draw_sphere(synth.background(3), (150, 150), 30)
    img = synth.draw_sphere(img, (480, 150), 30)
    for prev in ((150.0, 150.0), (480.0, 150.0)):
        det = sphere.detect(img, p, previous=prev)
        assert det is not None and abs(det.cx - prev[0]) <= 3.0


def test_params_validation(cfg):
    """Impossible values are refused."""
    good = dict(cfg['sphere'])
    for key, bad in (('min_radius_px', 200.0), ('min_edge_support', 0.0),
                     ('hough_perfectness', 1.5), ('edge_samples', 4)):
        with pytest.raises(ValueError):
            sphere.SphereParams(**dict(good, **{key: bad})).validate()


def test_detector_time(cfg):
    """Median time on the hall photo at most 50 ms on the dev machine."""
    p = params(cfg)
    img = cv2.imread(os.path.join(FIXTURES, 'sphere_hall_640.jpg'))
    sphere.detect(img, p)
    times = []
    for _ in range(20):
        t0 = time.perf_counter()
        sphere.detect(img, p)
        times.append(time.perf_counter() - t0)
    median_ms = 1000.0 * float(np.median(times))
    print(f'sphere detector median {median_ms:.1f} ms')
    assert median_ms <= 50.0
