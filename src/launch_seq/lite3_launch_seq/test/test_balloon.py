"""P0-A3, P0-A4, P0-A7, P0-A8: balloon detector on synthetic images."""

import time

import cv2
import numpy as np
import pytest

from lite3_launch_seq.core import balloon
import synth


def params(cfg) -> balloon.BalloonParams:
    """Detector parameters from the shipped config."""
    b = dict(cfg['balloon'])
    return balloon.BalloonParams.from_flat(b.pop('hue_ranges'), **b)


# Image fractions: centre and four corners. Each balloon is kept fully in
# the frame, since a clipped balloon's centroid is legitimately off.
FRACTIONS = [(0.5, 0.5), (0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
RADII = [8, 25, 70]


def place(frac, radius):
    """Pixel centre for an image fraction, inset so the balloon fits."""
    mx, my = radius + 4, radius * 1.15 + 4
    return (round(mx + frac[0] * (synth.W - 2 * mx)),
            round(my + frac[1] * (synth.H - 2 * my)))


@pytest.mark.parametrize('radius', RADII)
@pytest.mark.parametrize('frac', FRACTIONS)
def test_detects_balloon_centroid(cfg, frac, radius):
    """P0-A3: every size and position detected, centroid within 3 px."""
    pos = place(frac, radius)
    img = synth.scene(pos, radius, seed=pos[0] + radius)
    det = balloon.detect(img, params(cfg))
    assert det is not None, f'missed balloon r={radius} at {pos}'
    assert abs(det.cx - pos[0]) <= 3.0 and abs(det.cy - pos[1]) <= 3.0, \
        f'centroid {det.cx:.1f},{det.cy:.1f} vs {pos}'
    assert 0.5 <= det.confidence <= 1.0


def test_no_balloon(cfg):
    """P0-A4: clutter alone gives nothing."""
    for seed in range(5):
        assert balloon.detect(synth.background(seed), params(cfg)) is None


def test_red_rectangle_rejected(cfg):
    """P0-A4: a red rectangle (a sign, a box) is not a balloon."""
    img = synth.background(1)
    cv2.rectangle(img, (200, 150), (400, 260), synth.TARGET_BGR, -1)
    assert balloon.detect(img, params(cfg)) is None
    img = synth.background(1)
    cv2.rectangle(img, (300, 200), (360, 260), synth.TARGET_BGR, -1)
    assert balloon.detect(img, params(cfg)) is None, 'red square'


def test_red_strip_rejected(cfg):
    """P0-A4: a thin red strip (tape, a cable) is not a balloon."""
    img = synth.background(2)
    cv2.rectangle(img, (50, 300), (600, 312), synth.TARGET_BGR, -1)
    assert balloon.detect(img, params(cfg)) is None


def test_larger_wins_then_track_holds(cfg):
    """P0-A8: the larger of two wins; a similar newcomer loses to the track."""
    p = params(cfg)
    img = synth.draw_balloon(synth.background(3), (150, 240), 20)
    img = synth.draw_balloon(img, (480, 240), 20 * 1.414)
    det = balloon.detect(img, p)
    assert det is not None and abs(det.cx - 480) <= 3

    img2 = synth.draw_balloon(synth.background(3), (150, 240), 30)
    img2 = synth.draw_balloon(img2, (480, 240), 27)
    det2 = balloon.detect(img2, p, previous=(480.0, 240.0))
    assert det2 is not None and abs(det2.cx - 480) <= 3


def test_other_hue_ignored(cfg):
    """A blue balloon is not the red target."""
    img = synth.draw_balloon(synth.background(4), (320, 240), 30,
                             colour=synth.RED_BGR)
    assert balloon.detect(img, params(cfg)) is None


def test_hue_ranges_validation():
    """Odd-length or out-of-range hue lists are refused."""
    kw = dict(min_saturation=1, min_value=1, detect_width_px=0, blur_px=0,
              morph_px=0, min_area_px=1, max_area_frac=1, min_circularity=0,
              min_solidity=0, max_aspect=9, max_rect_fill=1,
              track_gate_px=1, track_bonus=1)
    with pytest.raises(ValueError):
        balloon.BalloonParams.from_flat([0, 10, 170], **kw)
    with pytest.raises(ValueError):
        balloon.BalloonParams.from_flat([10, 5], **kw)
    with pytest.raises(ValueError):
        balloon.BalloonParams.from_flat([0, 200], **kw)


def test_detector_time(cfg):
    """P0-A7: median time per 640 x 480 frame at most 10 ms (target)."""
    p = params(cfg)
    img = synth.scene((300, 200), 25)
    balloon.detect(img, p)
    times = []
    for _ in range(50):
        t0 = time.perf_counter()
        balloon.detect(img, p)
        times.append(time.perf_counter() - t0)
    median_ms = 1000.0 * float(np.median(times))
    print(f'detector median {median_ms:.2f} ms')
    assert median_ms <= 10.0


def test_overlay_shape(cfg):
    """The debug overlay keeps the image size."""
    img = synth.scene((320, 240), 25)
    det = balloon.detect(img, params(cfg))
    out = balloon.draw_overlay(img, det, 'ALIGNING err=+0')
    assert out.shape == img.shape
