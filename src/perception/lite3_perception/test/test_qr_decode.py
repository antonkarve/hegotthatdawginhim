"""P3 Q1: QR decoding (core/qr_decode.py) on bag fixtures and generated codes."""

import os

import cv2
from lite3_perception.core.qr_decode import crop_box, decode, decode_crop
from lite3_perception.core.qr_sheet import qr_modules, raster
import numpy as np
import pytest
import yaml

FIXTURES = os.path.join(os.path.dirname(__file__), 'fixtures', 'qr')
with open(os.path.join(FIXTURES, 'expected.yaml')) as f:
    EXPECTED = yaml.safe_load(f)
LONG = 'Second survivor is in the cleaning room.'


@pytest.mark.parametrize('name', sorted(EXPECTED))
def test_bag_fixture_decodes(name):
    img = cv2.imread(os.path.join(FIXTURES, name))
    assert img is not None, name
    texts = [r.text for r in decode(img).results]
    assert texts == [EXPECTED[name]]


def _scene(module_px, text=LONG, size=(720, 1280), at=(300, 500),
           angle=0.0, blur=0.0, jpeg=None, scale=1.0):
    """A generated code pasted on a grey wall; returns (image, box)."""
    code = raster(qr_modules(text), module_px)
    if scale != 1.0:
        code = cv2.resize(code, None, fx=scale, fy=scale,
                          interpolation=cv2.INTER_AREA)
    wall = np.full(size, 150, np.uint8)
    h, w = code.shape
    y, x = at
    wall[y:y + h, x:x + w] = code
    if angle:
        m = cv2.getRotationMatrix2D((x + w / 2, y + h / 2), angle, 1.0)
        wall = cv2.warpAffine(wall, m, (size[1], size[0]),
                              borderValue=150)
    if blur:
        wall = cv2.GaussianBlur(wall, (0, 0), blur)
    if jpeg:
        ok, enc = cv2.imencode('.jpg', wall, [cv2.IMWRITE_JPEG_QUALITY,
                                              jpeg])
        wall = cv2.imdecode(enc, cv2.IMREAD_GRAYSCALE)
    return wall, (x + w / 2, y + h / 2, w, h)


@pytest.mark.parametrize('module_px, angle, blur, jpeg', [
    (4, 0, 0, None), (3, 10, 0, None), (4, 0, 0.8, 70), (6, -20, 0, 80)])
def test_generated_codes_decode_with_box(module_px, angle, blur, jpeg):
    img, box = _scene(module_px, angle=angle, blur=blur, jpeg=jpeg)
    (r,) = decode(img).results
    assert r.text == LONG
    cx, cy, w, h = r.bbox
    assert abs(cx - box[0]) < 0.25 * box[2] and abs(cy - box[1]) < 0.25 * \
        box[3]


def test_bgr_and_gray_agree():
    gray, _ = _scene(4)
    bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    assert [r.text for r in decode(bgr).results] == [LONG]


def test_no_code_no_result():
    assert decode(np.full((480, 640), 128, np.uint8)).results == []


def test_too_small_for_frame_decodes_through_upscaled_crop():
    # About 1.3 pixels per module: too small for the whole frame.
    img, box = _scene(8, scale=0.16)
    assert decode(img).results == []
    results, upscaled = decode_crop(img, box, 0.2, 2.0)
    assert upscaled and [r.text for r in results] == [LONG]
    cx, cy, _, _ = results[0].bbox
    assert abs(cx - box[0]) < 3 and abs(cy - box[1]) < 3   # source pixels


def test_crop_at_1x_when_large_enough():
    img, box = _scene(4)
    results, upscaled = decode_crop(img, box, 0.2, 2.0)
    assert not upscaled and results[0].text == LONG


def test_crop_box_clipped_and_degenerate():
    assert crop_box((100, 200), (5, 5, 20, 20), 0.2) == (0, 0, 17, 17)
    assert crop_box((100, 200), (300, 50, 10, 10), 0.2) is None


def test_with_errors_counts_undecodable_finds():
    img, _ = _scene(4)
    # Smear the data area so the finder patterns remain but data is lost.
    y0, x0 = 300 + 4 * 4 + 4 * 9, 500 + 4 * 4 + 4 * 9
    img[y0:y0 + 60, x0:x0 + 60] = cv2.GaussianBlur(
        img[y0:y0 + 60, x0:x0 + 60], (0, 0), 6)
    stats = decode(img, with_errors=True)
    assert stats.results == [] and stats.undecoded >= 1
