"""P7 (added): boxes on a downscaled relay frame map to camera_info pixels."""

import numpy as np
import pytest

from lite3_perception.core.detection import (
    ClassMap, Detection, postprocess, preprocess, scale_to_camera)
from lite3_perception.core.images import downscale_to_width


def test_scale_identity_and_unknown_sizes():
    d = [Detection('survivor', 0.9, 10, 20, 30, 40)]
    assert scale_to_camera(d, 1280, 720, 1280, 720) == d
    assert scale_to_camera(d, 832, 468, 0, 0) == d


def test_scale_up_from_relay_width():
    d = [Detection('qr_code', 0.5, 83.2, 46.8, 166.4, 93.6)]
    (s,) = scale_to_camera(d, 832, 468, 1280, 720)
    assert (s.x1, s.y1, s.x2, s.y2) == pytest.approx((128, 72, 256, 144))
    assert s.class_name == 'qr_code' and s.score == 0.5


def test_pipeline_box_on_downscaled_frame_within_1px():
    # A synthetic raw output: one box in letterbox pixels of a 416 model.
    full = np.zeros((720, 1280, 3), np.uint8)
    small = downscale_to_width(full, 832)
    cmap = ClassMap({0: 'survivor'}, 1)
    out = []
    for img in (full, small):
        _, lb = preprocess(img, 416)
        raw = np.zeros((1, 5, 1), np.float32)
        # centre (208, 208), 104 x 52 in model pixels: same scene content
        raw[0, :4, 0] = (208, 208, 104, 52)
        raw[0, 4, 0] = 0.9
        dets = postprocess(raw, lb, cmap, 0.35, 0.5, 10)
        h, w = img.shape[:2]
        out.append(scale_to_camera(dets, w, h, 1280, 720)[0])
    a, b = out
    assert max(abs(a.x1 - b.x1), abs(a.y1 - b.y1), abs(a.x2 - b.x2),
               abs(a.y2 - b.y2)) <= 1.0
