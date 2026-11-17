"""Decode camera images to BGR arrays without ROS types."""

from typing import Dict, Tuple

import cv2
import numpy as np

# encoding -> (bytes per pixel, channels in the buffer, cv2 conversion or None)
_RAW: Dict[str, Tuple[int, int, object]] = {
    'bgr8': (3, 3, None),
    'rgb8': (3, 3, cv2.COLOR_RGB2BGR),
    'bgra8': (4, 4, cv2.COLOR_BGRA2BGR),
    'rgba8': (4, 4, cv2.COLOR_RGBA2BGR),
    'mono8': (1, 1, cv2.COLOR_GRAY2BGR),
    # 2 bytes per pixel, packed as 2-channel rows for cv2.
    'yuv422_yuy2': (2, 2, cv2.COLOR_YUV2BGR_YUY2),
    'yuv422': (2, 2, cv2.COLOR_YUV2BGR_UYVY),      # ROS name for UYVY
}

SUPPORTED_RAW_ENCODINGS = tuple(sorted(_RAW))


class ImageDecodeError(ValueError):
    """Raised when an image cannot be decoded."""


def decode_raw(data: bytes, width: int, height: int, step: int,
               encoding: str) -> np.ndarray:
    """
    Decode a raw image buffer (sensor_msgs/Image fields) to BGR uint8.

    Row padding (step larger than width x bytes per pixel) is removed.
    """
    if encoding not in _RAW:
        raise ImageDecodeError(
            f"unsupported encoding '{encoding}' "
            f'(supported: {", ".join(SUPPORTED_RAW_ENCODINGS)})')
    bpp, channels, conversion = _RAW[encoding]
    if width <= 0 or height <= 0:
        raise ImageDecodeError(f'bad image size {width} x {height}')
    if encoding.startswith('yuv422') and width % 2:
        raise ImageDecodeError('yuv422 images need an even width')
    row_bytes = width * bpp
    if step < row_bytes:
        raise ImageDecodeError(f'step {step} < width x bpp {row_bytes}')
    if len(data) < step * height:
        raise ImageDecodeError(
            f'buffer has {len(data)} bytes, expected {step * height}')
    buf = np.frombuffer(data, dtype=np.uint8, count=step * height)
    rows = buf.reshape(height, step)[:, :row_bytes]
    img = rows.reshape(height, width, channels)
    if conversion is None:
        return np.ascontiguousarray(img)
    if channels == 1:
        img = img[:, :, 0]
    return cv2.cvtColor(np.ascontiguousarray(img), conversion)


def decode_compressed(data: bytes) -> np.ndarray:
    """Decode JPEG or PNG bytes (sensor_msgs/CompressedImage) to BGR uint8."""
    buf = np.frombuffer(data, dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_COLOR) if buf.size else None
    if img is None:
        raise ImageDecodeError('compressed image could not be decoded')
    return img


def encode_jpeg(img_bgr: np.ndarray, quality: int) -> bytes:
    """Encode a BGR image as JPEG bytes."""
    ok, buf = cv2.imencode('.jpg', img_bgr,
                           [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise ImageDecodeError('JPEG encoding failed')
    return buf.tobytes()


def downscale_to_width(img: np.ndarray, max_width: int) -> np.ndarray:
    """Shrink an image to at most max_width, keeping aspect ratio."""
    h, w = img.shape[:2]
    if max_width <= 0 or w <= max_width:
        return img
    new_h = max(1, round(h * max_width / w))
    return cv2.resize(img, (max_width, new_h), interpolation=cv2.INTER_AREA)
