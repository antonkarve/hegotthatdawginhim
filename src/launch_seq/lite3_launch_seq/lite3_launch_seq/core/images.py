"""Decode camera image buffers to BGR arrays without ROS types."""

from typing import Dict, Tuple

import cv2
import numpy as np

# encoding -> (bytes per pixel, channels in the buffer, cv2 conversion or None)
_RAW: Dict[str, Tuple[int, int, object]] = {
    'bgr8': (3, 3, None),
    'rgb8': (3, 3, cv2.COLOR_RGB2BGR),
    'bgra8': (4, 4, cv2.COLOR_BGRA2BGR),
    'rgba8': (4, 4, cv2.COLOR_RGBA2BGR),
    'yuv422_yuy2': (2, 2, cv2.COLOR_YUV2BGR_YUY2),
}


class ImageDecodeError(ValueError):
    """Raised when an image cannot be decoded."""


def decode_raw(data: bytes, width: int, height: int, step: int,
               encoding: str) -> np.ndarray:
    """Decode a sensor_msgs/Image buffer to BGR uint8, dropping row padding."""
    if encoding not in _RAW:
        raise ImageDecodeError(f"unsupported encoding '{encoding}'")
    bpp, channels, conversion = _RAW[encoding]
    row_bytes = width * bpp
    if width <= 0 or height <= 0 or step < row_bytes \
            or len(data) < step * height:
        raise ImageDecodeError(
            f'bad image buffer: {width} x {height}, step {step}, '
            f'{len(data)} bytes')
    buf = np.frombuffer(data, dtype=np.uint8, count=step * height)
    img = buf.reshape(height, step)[:, :row_bytes].reshape(
        height, width, channels)
    img = np.ascontiguousarray(img)
    return img if conversion is None else cv2.cvtColor(img, conversion)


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
    """Shrink an image to at most max_width, keeping the aspect ratio."""
    h, w = img.shape[:2]
    if max_width <= 0 or w <= max_width:
        return img
    return cv2.resize(img, (max_width, max(1, round(h * max_width / w))),
                      interpolation=cv2.INTER_AREA)
