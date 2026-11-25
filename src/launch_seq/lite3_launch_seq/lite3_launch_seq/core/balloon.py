"""
Balloon detector: colour threshold plus shape checks (spec section 4).

Pure OpenCV and numpy; no ROS types.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class BalloonParams:
    """Detector thresholds; every value comes from config/launch_seq.yaml."""

    # Each range is (h_lo, h_hi) in OpenCV hue units (0-179). Two ranges
    # cover red, whose hue wraps at 0/180.
    hue_ranges: Tuple[Tuple[int, int], ...]
    min_saturation: int
    min_value: int
    detect_width_px: int          # downscale to this width first; 0 = off
    blur_px: int                  # odd Gaussian kernel; 0 or 1 = off
    morph_px: int                 # open/close kernel size; 0 = off
    min_area_px: float            # at full resolution
    max_area_frac: float          # of the full image area
    min_circularity: float        # 4 pi A / P^2, 1 for a circle
    min_solidity: float           # area / convex hull area
    max_aspect: float             # bounding box long side / short side
    max_rect_fill: float          # area / min-area rectangle; disc 0.785
    track_gate_px: float          # at full resolution
    track_bonus: float            # score multiplier near the previous centroid

    @staticmethod
    def from_flat(hue_ranges_flat: Sequence[int], **kw) -> 'BalloonParams':
        """Build from a flat [lo, hi, lo, hi, ...] list as stored in YAML."""
        flat = [int(v) for v in hue_ranges_flat]
        if not flat or len(flat) % 2:
            raise ValueError('hue_ranges needs pairs of [lo, hi]')
        pairs = tuple((flat[i], flat[i + 1]) for i in range(0, len(flat), 2))
        for lo, hi in pairs:
            if not (0 <= lo <= hi <= 179):
                raise ValueError(f'bad hue range [{lo}, {hi}]')
        return BalloonParams(hue_ranges=pairs, **kw)


@dataclass(frozen=True)
class Detection:
    """One balloon detection, in full-resolution pixel coordinates."""

    cx: float
    cy: float
    radius: float                 # radius of a circle of the same area
    area: float
    circularity: float
    solidity: float
    confidence: float             # 0-1


def colour_mask(bgr: np.ndarray, p: BalloonParams) -> np.ndarray:
    """Binary mask (uint8 0/255) of balloon-coloured pixels."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lo, hi in p.hue_ranges:
        mask |= cv2.inRange(hsv, (lo, p.min_saturation, p.min_value),
                            (hi, 255, 255))
    if p.morph_px > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                      (p.morph_px, p.morph_px))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask


def _confidence(circularity: float, solidity: float,
                p: BalloonParams) -> float:
    """Map shape quality to 0-1: 0.5 at the thresholds, 1 for a disc."""
    def ramp(v: float, lo: float) -> float:
        if lo >= 1.0:
            return 1.0
        return min(1.0, max(0.0, (v - lo) / (1.0 - lo)))
    return 0.5 + 0.5 * min(ramp(circularity, p.min_circularity),
                           ramp(solidity, p.min_solidity))


def candidates(bgr: np.ndarray, p: BalloonParams) -> List[Detection]:
    """All blobs that pass the shape checks, unordered."""
    full_h, full_w = bgr.shape[:2]
    scale = 1.0
    img = bgr
    if 0 < p.detect_width_px < full_w:
        scale = full_w / float(p.detect_width_px)
        img = cv2.resize(bgr, (p.detect_width_px, round(full_h / scale)),
                         interpolation=cv2.INTER_AREA)
    if p.blur_px > 1:
        k = p.blur_px | 1
        img = cv2.GaussianBlur(img, (k, k), 0)
    mask = colour_mask(img, p)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    max_area = p.max_area_frac * full_w * full_h
    out = []
    for c in contours:
        area_s = cv2.contourArea(c)
        if area_s <= 0:
            continue
        area = area_s * scale * scale
        if area < p.min_area_px or area > max_area:
            continue
        perim = cv2.arcLength(c, True)
        if perim <= 0:
            continue
        circ = min(1.0, 4.0 * math.pi * area_s / (perim * perim))
        hull = cv2.contourArea(cv2.convexHull(c))
        sol = area_s / hull if hull > 0 else 0.0
        rw, rh = cv2.minAreaRect(c)[1]
        aspect = max(rw, rh) / max(1.0, min(rw, rh))
        fill = area_s / (rw * rh) if rw * rh > 0 else 1.0
        # Rectangles (signs, boxes, tape) fill their minimum-area rectangle;
        # a disc or ellipse fills pi/4 of it.
        if (circ < p.min_circularity or sol < p.min_solidity
                or aspect > p.max_aspect or fill > p.max_rect_fill):
            continue
        m = cv2.moments(c)
        if m['m00'] <= 0:
            continue
        # Moments of the scaled contour; +0.5 maps pixel corners to centres.
        cx = (m['m10'] / m['m00']) * scale + 0.5 * (scale - 1.0)
        cy = (m['m01'] / m['m00']) * scale + 0.5 * (scale - 1.0)
        out.append(Detection(
            cx=cx, cy=cy, radius=math.sqrt(area / math.pi), area=area,
            circularity=circ, solidity=sol,
            confidence=_confidence(circ, sol, p)))
    return out


def score(d: Detection, p: BalloonParams,
          previous: Optional[Tuple[float, float]]) -> float:
    """Rank candidates: larger, rounder, and near the last track win."""
    s = math.sqrt(d.area) * d.circularity * d.solidity
    if previous is not None:
        if math.hypot(d.cx - previous[0], d.cy - previous[1]) \
                <= p.track_gate_px:
            s *= p.track_bonus
    return s


def detect(bgr: np.ndarray, p: BalloonParams,
           previous: Optional[Tuple[float, float]] = None
           ) -> Optional[Detection]:
    """Return the best balloon in a BGR image, or None."""
    cands = candidates(bgr, p)
    if not cands:
        return None
    return max(cands, key=lambda d: score(d, p, previous))


def draw_overlay(bgr: np.ndarray, det: Optional[Detection],
                 text: str) -> np.ndarray:
    """Copy of the image with the centre line, detection and a status line."""
    out = bgr.copy()
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h - 1), (255, 255, 255), 1)
    if det is not None:
        c = (int(round(det.cx)), int(round(det.cy)))
        cv2.circle(out, c, max(2, int(round(det.radius))), (0, 255, 0), 2)
        cv2.drawMarker(out, c, (0, 255, 0), cv2.MARKER_CROSS, 12, 2)
    cv2.putText(out, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(out, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 1, cv2.LINE_AA)
    return out
