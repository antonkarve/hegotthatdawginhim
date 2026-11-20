"""
QR decoding behind one function (spec 6.3), so the decoder can be swapped.

ROS-free. zxing-cpp both finds and decodes codes in a whole frame
(decode()), and decode_crop() reads a code from a detection box, upscaled
once if the 1x attempt fails. Boxes are axis-aligned boxes of the code's
corner points, in source-image pixels.
"""

from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class QrResult:
    """One decoded code."""

    text: str
    corners: Tuple[Tuple[float, float], ...]   # tl, tr, br, bl (pixels)

    @property
    def bbox(self) -> Tuple[float, float, float, float]:
        """Axis-aligned box of the corners: cx, cy, w, h."""
        xs = [c[0] for c in self.corners]
        ys = [c[1] for c in self.corners]
        return ((min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0,
                max(xs) - min(xs), max(ys) - min(ys))


@dataclass(frozen=True)
class DecodeStats:
    """What one decode call found: decoded codes and undecoded finds."""

    results: List[QrResult]
    undecoded: int = 0


def _gray(image: np.ndarray) -> np.ndarray:
    if image.ndim == 3:
        return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return image


def decode(image: np.ndarray, with_errors: bool = False) -> DecodeStats:
    """
    Find and decode every QR code in an image (grayscale or BGR), at 1x.

    with_errors: also count codes zxing-cpp found but could not decode
    (spec 6.3, APPROACH question); they are never returned as results.
    """
    import zxingcpp
    found = zxingcpp.read_barcodes(
        np.ascontiguousarray(_gray(image)),
        formats=zxingcpp.BarcodeFormat.QRCode, return_errors=with_errors)
    results, undecoded = [], 0
    for code in found:
        if not code.valid or not code.text:
            undecoded += 1
            continue
        p = code.position
        corners = tuple((float(c.x), float(c.y)) for c in (
            p.top_left, p.top_right, p.bottom_right, p.bottom_left))
        results.append(QrResult(code.text, corners))
    return DecodeStats(results, undecoded)


def crop_box(shape: Tuple[int, ...], box: Tuple[float, float, float, float],
             margin: float) -> Optional[Tuple[int, int, int, int]]:
    """Pixel window x0, y0, x1, y1 of a box grown by margin, clipped."""
    cx, cy, w, h = box
    w2, h2 = w * (1.0 + margin) / 2.0, h * (1.0 + margin) / 2.0
    x0, y0 = max(0, int(cx - w2)), max(0, int(cy - h2))
    x1 = min(shape[1], int(np.ceil(cx + w2)))
    y1 = min(shape[0], int(np.ceil(cy + h2)))
    if x1 - x0 < 2 or y1 - y0 < 2:
        return None
    return x0, y0, x1, y1


def decode_crop(image: np.ndarray, box: Tuple[float, float, float, float],
                margin: float, upscale: float) -> Tuple[List[QrResult], bool]:
    """
    Decode a code inside a detection box (crop path, spec 6.3).

    The box (cx, cy, w, h) is grown by margin and cropped; decoded at 1x,
    else once more after a cubic upscale. Returns the results in source
    pixels and whether the upscale was needed.
    """
    window = crop_box(image.shape, box, margin)
    if window is None:
        return [], False
    x0, y0, x1, y1 = window
    crop = _gray(image)[y0:y1, x0:x1]
    results = decode(crop).results
    upscaled = False
    scale = 1.0
    if not results and upscale > 1.0:
        upscaled, scale = True, upscale
        big = cv2.resize(crop, None, fx=upscale, fy=upscale,
                         interpolation=cv2.INTER_CUBIC)
        results = decode(big).results
    out = [QrResult(r.text, tuple((x / scale + x0, y / scale + y0)
                                  for x, y in r.corners)) for r in results]
    return out, upscaled
