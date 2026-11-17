"""Tests for core/images.py (spec 6.1 inputs)."""

import cv2
import numpy as np
import pytest

from lite3_perception.core.images import (
    decode_compressed, decode_raw, downscale_to_width, encode_jpeg,
    ImageDecodeError)


def _bgr(h=4, w=6):
    rng = np.random.default_rng(0)
    return rng.integers(0, 256, (h, w, 3), dtype=np.uint8)


def test_bgr8_passthrough():
    img = _bgr()
    out = decode_raw(img.tobytes(), 6, 4, 18, 'bgr8')
    np.testing.assert_array_equal(out, img)


def test_rgb8_swapped():
    img = _bgr()
    rgb = img[:, :, ::-1].copy()
    out = decode_raw(rgb.tobytes(), 6, 4, 18, 'rgb8')
    np.testing.assert_array_equal(out, img)


def test_row_padding_removed():
    img = _bgr()
    padded = np.zeros((4, 24), dtype=np.uint8)
    padded[:, :18] = img.reshape(4, 18)
    out = decode_raw(padded.tobytes(), 6, 4, 24, 'bgr8')
    np.testing.assert_array_equal(out, img)


def test_mono8_to_three_channels():
    gray = np.arange(24, dtype=np.uint8).reshape(4, 6)
    out = decode_raw(gray.tobytes(), 6, 4, 6, 'mono8')
    assert out.shape == (4, 6, 3)
    np.testing.assert_array_equal(out[:, :, 0], gray)
    np.testing.assert_array_equal(out[:, :, 2], gray)


def test_yuy2_matches_cv2():
    # Uniform grey in YUY2: Y=128, U=V=128 for every pixel pair.
    yuy2 = np.full((4, 12), 128, dtype=np.uint8)
    out = decode_raw(yuy2.tobytes(), 6, 4, 12, 'yuv422_yuy2')
    assert out.shape == (4, 6, 3)
    assert np.all(np.abs(out.astype(int) - 128) <= 2)
    # Y varies along the row and is preserved in luminance.
    yuy2[:, 0::2] = np.array([16, 16, 128, 128, 235, 235], dtype=np.uint8)
    out = decode_raw(yuy2.tobytes(), 6, 4, 12, 'yuv422_yuy2')
    expected = cv2.cvtColor(yuy2.reshape(4, 6, 2), cv2.COLOR_YUV2BGR_YUY2)
    np.testing.assert_array_equal(out, expected)
    assert out[0, 0, 0] < out[0, 2, 0] < out[0, 4, 0]


@pytest.mark.parametrize('args', [
    (bytes(72), 6, 4, 18, 'bayer_rggb8'),     # unsupported encoding
    (bytes(10), 6, 4, 18, 'bgr8'),            # buffer too short
    (bytes(72), 6, 4, 12, 'bgr8'),            # step too small
    (bytes(72), 0, 4, 18, 'bgr8'),            # zero width
    (bytes(40), 5, 4, 10, 'yuv422_yuy2'),     # odd width
])
def test_bad_raw_rejected(args):
    with pytest.raises(ImageDecodeError):
        decode_raw(*args)


def test_jpeg_round_trip():
    img = np.full((48, 64, 3), (10, 120, 240), dtype=np.uint8)
    out = decode_compressed(encode_jpeg(img, 95))
    assert out.shape == img.shape
    assert np.abs(out.astype(int) - img.astype(int)).max() <= 4


def test_bad_compressed_rejected():
    with pytest.raises(ImageDecodeError):
        decode_compressed(b'not a jpeg')
    with pytest.raises(ImageDecodeError):
        decode_compressed(b'')


def test_downscale():
    img = np.zeros((720, 1280, 3), dtype=np.uint8)
    assert downscale_to_width(img, 640).shape == (360, 640, 3)
    assert downscale_to_width(img, 2000) is img
    assert downscale_to_width(img, 0) is img
