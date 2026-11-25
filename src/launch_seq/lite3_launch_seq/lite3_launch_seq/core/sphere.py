"""
Sphere detector by shape, independent of colour (spec section 4).

The target sphere has a light inside whose colour changes, and the room
lighting varies, so only its outline is reliable. OpenCV's HOUGH_GRADIENT_ALT
proposes circles on a grey image. Each proposal is refitted to its edge
points and must then show an edge perpendicular to the circle around most of
its circumference, edges facing most directions (unlike boxes and frames),
and an interior that differs from its surroundings. The best-scoring
proposal wins.

Limitation: a sphere with the same brightness as what is behind it has no
grey edge and is missed.

Pure OpenCV and numpy; no ROS types.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import cv2
import numpy as np

from .balloon import Detection


@dataclass(frozen=True)
class SphereParams:
    """Detector values; every value comes from config/launch_seq.yaml."""

    detect_width_px: int          # downscale to this width first; 0 = off
    blur_px: int                  # odd Gaussian kernel; 0 or 1 = off
    min_radius_px: float          # at full resolution
    max_radius_px: float          # at full resolution
    hough_dp: float               # accumulator resolution divisor
    hough_min_dist_px: float      # between proposal centres, full resolution
    canny_high: float             # Hough's internal Canny upper threshold
    hough_perfectness: float      # 0-1; lower gives more proposals
    max_candidates: int           # proposals verified per frame
    edge_samples: int             # points checked around each circle
    edge_grad_min: float          # Sobel magnitude counted as an edge
    min_edge_support: float       # fraction of the circumference on an edge
    min_orientation_cover: float  # fraction of 8 edge-direction bins seen
    max_interior_std: float       # grey std inside; above it, uniformity 0
    min_contrast: float           # abs(inside mean - ring outside mean), grey
    track_gate_px: float          # at full resolution
    track_bonus: float            # score multiplier near the previous centre

    def validate(self) -> None:
        """Raise ValueError for values that cannot work."""
        if not 0.0 < self.min_radius_px < self.max_radius_px:
            raise ValueError('need 0 < min_radius_px < max_radius_px')
        for name in ('hough_dp', 'hough_min_dist_px', 'canny_high',
                     'edge_grad_min', 'max_interior_std'):
            if getattr(self, name) <= 0.0:
                raise ValueError(f'{name} must be positive')
        if not 0.0 < self.hough_perfectness <= 1.0:
            raise ValueError('hough_perfectness must be in (0, 1]')
        if self.max_candidates < 1 or self.edge_samples < 8:
            raise ValueError('max_candidates >= 1 and edge_samples >= 8')
        for name in ('min_edge_support', 'min_orientation_cover'):
            if not 0.0 < getattr(self, name) <= 1.0:
                raise ValueError(f'{name} must be in (0, 1]')


@dataclass(frozen=True)
class _Scored:
    det: Detection
    score: float


def _grey(bgr: np.ndarray, p: SphereParams) -> Tuple[np.ndarray, float]:
    """Downscaled, blurred grey image and the full/downscaled scale."""
    full_h, full_w = bgr.shape[:2]
    scale = 1.0
    img = bgr
    if 0 < p.detect_width_px < full_w:
        scale = full_w / float(p.detect_width_px)
        img = cv2.resize(bgr, (p.detect_width_px, round(full_h / scale)),
                         interpolation=cv2.INTER_AREA)
    # Brightest channel (HSV value): a lit sphere of any hue is bright in
    # it, where plain grey can match the background (green on grey).
    grey = img.max(axis=2)
    if p.blur_px > 1:
        k = p.blur_px | 1
        grey = cv2.GaussianBlur(grey, (k, k), 0)
    return grey, scale


def _fit_circle(xs: np.ndarray, ys: np.ndarray
                ) -> Optional[Tuple[float, float, float]]:
    """Least-squares circle through points (Kasa fit), or None."""
    a = np.column_stack([xs, ys, np.ones_like(xs)])
    b = -(xs * xs + ys * ys)
    try:
        (d, e, f), *_ = np.linalg.lstsq(a, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy = -d / 2.0, -e / 2.0
    r2 = cx * cx + cy * cy - f
    if r2 <= 0.0:
        return None
    return float(cx), float(cy), float(math.sqrt(r2))


def _edges(gx: np.ndarray, gy: np.ndarray, cx: float, cy: float, r: float,
           n: int, band: float, min_cos: float, grad_min: float
           ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray,
                      np.ndarray]:
    """
    Look for the strongest radial edge near each sample on a circle.

    Return per sample: edge found, edge x, edge y, sample inside the image,
    edge orientation (radians, modulo pi).
    """
    h, w = gx.shape
    theta = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    c, s = np.cos(theta), np.sin(theta)
    offsets = np.linspace(-band, band, max(3, int(2 * band) + 1))
    rad = r + offsets[None, :]
    fx, fy = cx + rad * c[:, None], cy + rad * s[:, None]
    px = np.clip(np.rint(fx), 0, w - 1).astype(int)
    py = np.clip(np.rint(fy), 0, h - 1).astype(int)
    vx, vy = gx[py, px], gy[py, px]
    radial = np.abs(vx * c[:, None] + vy * s[:, None])
    mag = np.hypot(vx, vy)
    best = np.argmax(radial, axis=1)
    rows = np.arange(n)
    g_r = radial[rows, best]
    ok = (g_r >= grad_min) & (g_r >= min_cos * mag[rows, best])
    inside = ((cx + r * c >= 0) & (cx + r * c <= w - 1)
              & (cy + r * s >= 0) & (cy + r * s <= h - 1))
    orient = np.mod(np.arctan2(vy[rows, best], vx[rows, best]), math.pi)
    return ok, fx[rows, best], fy[rows, best], inside, orient


def _verify(grey: np.ndarray, gx: np.ndarray, gy: np.ndarray,
            cx: float, cy: float, r: float, p: SphereParams
            ) -> Optional[Tuple[float, float, float, float, float]]:
    """
    Check one proposal in downscaled pixels.

    A loose search finds edge points near the proposal and refits the
    circle; the support is then counted on the refitted circle with a tight
    band and direction, so corners and straight edges that happen to touch
    a circle do not add up to one. Return (cx, cy, r, edge_support,
    uniformity), or None if a check fails.
    """
    ok, ex, ey, _, _ = _edges(gx, gy, cx, cy, r, p.edge_samples,
                              max(2.0, 0.15 * r), 0.7, p.edge_grad_min)
    if ok.sum() < 8:
        return None
    fit = _fit_circle(ex[ok], ey[ok])
    if fit is None or abs(fit[2] - r) > 0.3 * r \
            or math.hypot(fit[0] - cx, fit[1] - cy) > 0.3 * r:
        return None
    cx, cy, r = fit
    ok, _, _, inside, orient = _edges(gx, gy, cx, cy, r, p.edge_samples,
                                      max(1.5, 0.05 * r), 0.9,
                                      p.edge_grad_min)
    if inside.sum() < p.edge_samples // 2:
        return None
    # Samples outside the image cannot count for or against the circle.
    support = float(ok[inside].sum()) / float(inside.sum())
    if support < p.min_edge_support:
        return None
    # A circle's edge faces every direction; corners and straight edges of
    # boxes and frames face only a few.
    bins = np.unique((orient[ok] / math.pi * 8).astype(int) % 8)
    if bins.size / 8.0 < p.min_orientation_cover:
        return None

    h, w = grey.shape
    x0, x1 = max(0, int(cx - 1.5 * r)), min(w, int(cx + 1.5 * r) + 1)
    y0, y1 = max(0, int(cy - 1.5 * r)), min(h, int(cy + 1.5 * r) + 1)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    d = np.hypot(xx - cx, yy - cy)
    roi = grey[y0:y1, x0:x1].astype(np.float32)
    inner = roi[d <= 0.7 * r]
    ring = roi[(d >= 1.2 * r) & (d <= 1.5 * r)]
    if inner.size < 5 or ring.size < 5:
        return None
    if abs(float(inner.mean()) - float(ring.mean())) < p.min_contrast:
        return None
    uniformity = max(0.0, 1.0 - float(inner.std()) / p.max_interior_std)
    return cx, cy, r, support, uniformity


def candidates(bgr: np.ndarray, p: SphereParams,
               previous: Optional[Tuple[float, float]] = None
               ) -> List[_Scored]:
    """Return the circles that pass every check, best score first."""
    grey, scale = _grey(bgr, p)
    circles = cv2.HoughCircles(
        grey, cv2.HOUGH_GRADIENT_ALT, dp=p.hough_dp,
        minDist=max(1.0, p.hough_min_dist_px / scale),
        param1=p.canny_high, param2=p.hough_perfectness,
        minRadius=max(1, int(p.min_radius_px / scale)),
        maxRadius=max(2, int(math.ceil(p.max_radius_px / scale))))
    if circles is None:
        return []
    gx = cv2.Sobel(grey, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(grey, cv2.CV_32F, 0, 1, ksize=3)
    out = []
    for cx, cy, r in circles[0][:p.max_candidates]:
        v = _verify(grey, gx, gy, float(cx), float(cy), float(r), p)
        if v is None:
            continue
        vcx, vcy, vr, support, uniformity = v
        fx = vcx * scale + 0.5 * (scale - 1.0)
        fy = vcy * scale + 0.5 * (scale - 1.0)
        fr = vr * scale
        if not p.min_radius_px <= fr <= p.max_radius_px:
            continue
        ramp = (support - p.min_edge_support) / max(
            1e-6, 1.0 - p.min_edge_support)
        conf = 0.5 + 0.5 * min(1.0, max(0.0, ramp))
        score = support * uniformity
        if previous is not None and math.hypot(
                fx - previous[0], fy - previous[1]) <= p.track_gate_px:
            score *= p.track_bonus
        # circularity holds the edge support, solidity the uniformity.
        det = Detection(cx=fx, cy=fy, radius=fr, area=math.pi * fr * fr,
                        circularity=support, solidity=uniformity,
                        confidence=conf)
        out.append(_Scored(det, score))
    out.sort(key=lambda s: s.score, reverse=True)
    return out


def detect(bgr: np.ndarray, p: SphereParams,
           previous: Optional[Tuple[float, float]] = None
           ) -> Optional[Detection]:
    """Best sphere in a BGR image, or None."""
    found = candidates(bgr, p, previous)
    return found[0].det if found else None
