"""
Ball YOLO wrapper (plan P1-Y, Y6): decoding, load/unload, Hough refinement.

The model here is a tiny OpenVINO graph that returns fixed boxes whatever the
input, so the wrapper is tested without a trained model. The trained model
is judged on held-out clips (P1Y-A3, A4).
"""

import numpy as np
import pytest

from lite3_launch_seq.core import ball_yolo, sphere
import fixed_model
import synth

pytest.importorskip('openvino')

IMGSZ = fixed_model.IMGSZ


def make_model(tmp_path, boxes, names=('ball',)):
    """Fixed-output model in tmp_path (see fixed_model.py)."""
    return fixed_model.make_model(str(tmp_path / 'model_openvino'), boxes,
                                  names)


def params(model_dir, refine=True, **kw):
    """Build wrapper parameters for tests."""
    base = dict(model_dir=model_dir, class_name='ball', min_score=0.3,
                nms_iou=0.5, threads=1, refine=refine, refine_margin=0.3,
                track_gate_px=60.0, track_bonus=1.5)
    base.update(kw)
    return ball_yolo.BallYoloParams(**base)


def sphere_params(cfg):
    """Sphere detector parameters from the shipped config."""
    return sphere.SphereParams(**cfg['sphere'])


def test_needs_load_and_unload_frees(tmp_path, cfg):
    """Nothing is compiled until load(); unload() releases it."""
    m = make_model(tmp_path, [(300, 200, 60, 60, 0.9)])
    b = ball_yolo.BallYolo(params(m), sphere_params(cfg))
    img = synth.background(0)
    assert not b.loaded
    with pytest.raises(RuntimeError):
        b.detect(img)
    b.load()
    assert b.loaded and b.detect(img) is not None
    b.unload()
    assert not b.loaded


def test_boxes_in_image_pixels_and_nms(tmp_path, cfg):
    """Boxes come back in image pixels; overlaps merge; low scores drop."""
    m = make_model(tmp_path, [(300, 200, 60, 60, 0.9),
                              (304, 202, 62, 60, 0.6),
                              (100, 100, 40, 40, 0.2)])
    b = ball_yolo.BallYolo(params(m), sphere_params(cfg))
    b.load()
    rows = b.boxes(synth.background(0))
    assert rows.shape == (1, 5)
    assert np.allclose(rows[0, :4], (300, 200, 60, 60), atol=0.5)
    assert abs(rows[0, 4] - 0.9) < 1e-3  # CPU may infer in bf16


def test_hough_refines_centre(tmp_path, cfg):
    """A box 6 px off the sphere: the result is the sphere's centre."""
    m = make_model(tmp_path, [(306, 194, 66, 66, 0.8)])
    b = ball_yolo.BallYolo(params(m), sphere_params(cfg))
    b.load()
    img = synth.sphere_scene((300, 200), 30, 'blue')
    det = b.detect(img)
    assert det is not None and det.circularity == 1.0
    assert abs(det.cx - 300) <= 2 and abs(det.cy - 200) <= 2
    plain = ball_yolo.BallYolo(params(m, refine=False), sphere_params(cfg))
    plain.load()
    det = plain.detect(img)
    assert det.circularity == 0.0
    assert abs(det.cx - 306) <= 0.5 and abs(det.cy - 194) <= 0.5


def test_box_centre_when_hough_finds_nothing(tmp_path, cfg):
    """No sphere inside the box: the box centre is used."""
    m = make_model(tmp_path, [(320, 240, 60, 60, 0.8)])
    b = ball_yolo.BallYolo(params(m), sphere_params(cfg))
    b.load()
    det = b.detect(synth.background(2))
    assert det is not None and det.circularity == 0.0
    assert abs(det.cx - 320) <= 0.5 and abs(det.cy - 240) <= 0.5


def test_confidence_scale(tmp_path, cfg):
    """Confidence is 0.5 at min_score and 1 at score 1, as other detectors."""
    m = make_model(tmp_path, [(320, 240, 60, 60, 0.3 + 0.35)])
    b = ball_yolo.BallYolo(params(m, refine=False), sphere_params(cfg))
    b.load()
    det = b.detect(synth.background(0))
    assert abs(det.confidence - 0.75) < 1e-3


def test_track_prefers_previous(tmp_path, cfg):
    """Two balls of similar score: the one near the previous one wins."""
    m = make_model(tmp_path, [(150, 200, 50, 50, 0.8),
                              (480, 200, 50, 50, 0.7)])
    b = ball_yolo.BallYolo(params(m, refine=False), sphere_params(cfg))
    b.load()
    img = synth.background(0)
    assert abs(b.detect(img).cx - 150) < 1
    assert abs(b.detect(img, previous=(480.0, 200.0)).cx - 480) < 1


def test_class_must_exist(tmp_path, cfg):
    """A model without a 'ball' class is refused at construction."""
    m = make_model(tmp_path, [(320, 240, 60, 60, 0.8)], names=('item',))
    with pytest.raises(ValueError):
        ball_yolo.BallYolo(params(m), sphere_params(cfg))


def test_letterbox_shape():
    """640 x 480 becomes 1 x 3 x 416 x 416 in 0-1, with scale and pad."""
    x, s, px, py = ball_yolo.letterbox(synth.background(0), IMGSZ)
    assert x.shape == (1, 3, IMGSZ, IMGSZ) and x.dtype == np.float32
    assert 0.0 <= x.min() and x.max() <= 1.0
    assert abs(s - 0.65) < 1e-9 and px == 0 and py == 52
