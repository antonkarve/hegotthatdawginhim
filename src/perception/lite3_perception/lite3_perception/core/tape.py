"""
Final-cell red tape finder (spec 8.6).

ROS-free. find_tape() masks saturated red in the floor part of a BGR frame,
keeps long, thin connected components, merges collinear pieces (the tape may
be partly covered) and fits one line through them. The line is returned in
source-image pixels; placing it on the floor and on a cell boundary is done
by fusion and the hint tracker, which have the camera pose.
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np

Point = Tuple[float, float]


@dataclass(frozen=True)
class TapeParams:
    """Thresholds for find_tape (config/perception.yaml, tape_*)."""

    hue_low_max: int = 10             # red hue bands: [0, hue_low_max] ...
    hue_high_min: int = 165           # ... and [hue_high_min, 179] (OpenCV)
    sat_min: int = 35                 # walk A: washed-out tape at S 31-53
    val_min: int = 70
    roi_top: float = 0.0              # fraction of height above which red is ignored
    open_px: int = 3                  # morphological open kernel (0: none)
    min_component_px: int = 30        # smaller red specks are ignored
    min_elongation: float = 4.0       # component length / thickness
    merge_angle_deg: float = 6.0      # pieces within this angle ...
    merge_offset_px: float = 8.0      # ... and this distance from a line merge
    min_length_px: float = 80.0
    max_thickness_px: float = 25.0
    min_coverage: float = 0.5         # fraction of the line's length with red on it
    max_angle_deg: float = 60.0       # from image horizontal; steeper lines are rejected
    coverage_bin_px: float = 4.0


@dataclass(frozen=True)
class TapeLine:
    """A fitted tape line in source-image pixels."""

    p0: Point                         # left end (smaller x)
    p1: Point                         # right end
    thickness: float                  # pixels, across the line
    coverage: float                   # 0..1, fraction of the length with red
    pixels: int                       # red pixels on the line

    @property
    def length(self) -> float:
        """Length in pixels."""
        return math.hypot(self.p1[0] - self.p0[0], self.p1[1] - self.p0[1])

    @property
    def angle(self) -> float:
        """Angle from the image x axis, radians, in (-pi/2, pi/2]."""
        return math.atan2(self.p1[1] - self.p0[1], self.p1[0] - self.p0[0])

    @property
    def midpoint(self) -> Point:
        """Midpoint of the segment."""
        return ((self.p0[0] + self.p1[0]) / 2.0,
                (self.p0[1] + self.p1[1]) / 2.0)

    @property
    def score(self) -> float:
        """Confidence 0..1 (the coverage)."""
        return self.coverage


def red_mask(bgr: np.ndarray, p: TapeParams) -> np.ndarray:
    """Return a uint8 mask (255 = red) over the whole frame, ROI applied."""
    top = int(round(p.roi_top * bgr.shape[0]))
    hsv = cv2.cvtColor(bgr[top:], cv2.COLOR_BGR2HSV)
    low = cv2.inRange(hsv, (0, p.sat_min, p.val_min),
                      (p.hue_low_max, 255, 255))
    high = cv2.inRange(hsv, (p.hue_high_min, p.sat_min, p.val_min),
                       (179, 255, 255))
    mask = np.zeros(bgr.shape[:2], np.uint8)
    mask[top:] = cv2.bitwise_or(low, high)
    if p.open_px > 1:
        k = np.ones((p.open_px, p.open_px), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    return mask


@dataclass
class _Piece:
    pts: np.ndarray                   # N x 2 float (x, y)
    centre: np.ndarray
    direction: np.ndarray             # unit, x >= 0


def _axis(pts: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Centre and unit principal direction (x >= 0) of points."""
    centre = pts.mean(axis=0)
    cov = np.cov((pts - centre).T)
    w, v = np.linalg.eigh(cov)
    d = v[:, int(np.argmax(w))]
    if d[0] < 0 or (d[0] == 0 and d[1] < 0):
        d = -d
    return centre, d


def _extent(pts: np.ndarray, centre: np.ndarray,
            d: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Coordinates of points along and across a line."""
    rel = pts - centre
    along = rel @ d
    across = rel @ np.array([-d[1], d[0]])
    return along, across


def _thickness(across: np.ndarray) -> float:
    """Robust thickness: 5th to 95th percentile across the line, plus 1."""
    lo, hi = np.percentile(across, [5, 95])
    return float(hi - lo) + 1.0


def _pieces(mask: np.ndarray, p: TapeParams) -> List[_Piece]:
    """Elongated red components."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    out = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < p.min_component_px:
            continue
        x0, y0 = stats[i, cv2.CC_STAT_LEFT], stats[i, cv2.CC_STAT_TOP]
        w, h = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
        # Cheap pre-check: a component's length is at most its box
        # diagonal, so length / thickness ~ length^2 / area is at most
        # 2 * max(w, h)^2 / area.
        if 2.0 * max(w, h) ** 2 < p.min_elongation * \
                stats[i, cv2.CC_STAT_AREA]:
            continue
        ys, xs = np.nonzero(labels[y0:y0 + h, x0:x0 + w] == i)
        pts = np.stack([xs + x0, ys + y0], axis=1).astype(np.float64)
        centre, d = _axis(pts)
        along, across = _extent(pts, centre, d)
        length = float(along.max() - along.min()) + 1.0
        if length < p.min_elongation * _thickness(across):
            continue
        out.append(_Piece(pts, centre, d))
    return out


def _collinear(a: _Piece, b: _Piece, p: TapeParams) -> bool:
    """Whether two pieces lie on one line."""
    cos = abs(float(a.direction @ b.direction))
    if math.degrees(math.acos(min(1.0, cos))) > p.merge_angle_deg:
        return False
    normal = np.array([-a.direction[1], a.direction[0]])
    off_b = abs(float((b.centre - a.centre) @ normal))
    normal_b = np.array([-b.direction[1], b.direction[0]])
    off_a = abs(float((a.centre - b.centre) @ normal_b))
    return max(off_a, off_b) <= p.merge_offset_px


def _groups(pieces: List[_Piece], p: TapeParams) -> List[np.ndarray]:
    """Point sets of collinear piece groups (union-find)."""
    parent = list(range(len(pieces)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(len(pieces)):
        for j in range(i + 1, len(pieces)):
            if _collinear(pieces[i], pieces[j], p):
                parent[find(i)] = find(j)
    groups = {}
    for i, piece in enumerate(pieces):
        groups.setdefault(find(i), []).append(piece.pts)
    return [np.vstack(g) for g in groups.values()]


def _line(pts: np.ndarray, p: TapeParams) -> Optional[TapeLine]:
    """Fit and check one line through a point set."""
    centre, d = _axis(pts)
    along, across = _extent(pts, centre, d)
    lo, hi = float(along.min()), float(along.max())
    length = hi - lo
    if length < p.min_length_px:
        return None
    thickness = _thickness(across)
    if thickness > p.max_thickness_px:
        return None
    angle = abs(math.degrees(math.atan2(d[1], d[0])))
    if angle > p.max_angle_deg:
        return None
    bins = max(1, int(math.ceil(length / p.coverage_bin_px)))
    idx = np.clip(((along - lo) / p.coverage_bin_px).astype(int), 0, bins - 1)
    coverage = len(np.unique(idx)) / float(bins)
    if coverage < p.min_coverage:
        return None
    a = centre + lo * d
    b = centre + hi * d
    return TapeLine((float(a[0]), float(a[1])), (float(b[0]), float(b[1])),
                    thickness, coverage, int(len(pts)))


def find_tape(bgr: np.ndarray, p: TapeParams = TapeParams()
              ) -> Optional[TapeLine]:
    """Return the best tape line in a BGR frame, or None."""
    return best_line(find_lines(bgr, p))


def find_lines(bgr: np.ndarray, p: TapeParams = TapeParams()
               ) -> List[TapeLine]:
    """Return every tape line candidate that passes the checks."""
    pieces = _pieces(red_mask(bgr, p), p)
    lines = [_line(g, p) for g in _groups(pieces, p)]
    return [line for line in lines if line is not None]


def best_line(lines: List[TapeLine]) -> Optional[TapeLine]:
    """Longest well-covered line, or None."""
    if not lines:
        return None
    return max(lines, key=lambda line: line.length * line.coverage)


@dataclass(frozen=True)
class RotatedBox:
    """A line as a vision_msgs rotated box: centre, angle, length, thickness."""

    cx: float
    cy: float
    theta: float                      # radians, from the image x axis
    length: float                     # size_x
    thickness: float                  # size_y


def to_box(line: TapeLine, sx: float = 1.0, sy: float = 1.0) -> RotatedBox:
    """
    Pack a line into a rotated box, scaled by (sx, sy).

    The scale maps the decoded frame's pixels to camera_info pixels (a
    relay frame may be downscaled, spec 6.1).
    """
    x0, y0 = line.p0[0] * sx, line.p0[1] * sy
    x1, y1 = line.p1[0] * sx, line.p1[1] * sy
    theta = math.atan2(y1 - y0, x1 - x0)
    scale = math.hypot(sx * math.sin(theta), sy * math.cos(theta))
    return RotatedBox((x0 + x1) / 2.0, (y0 + y1) / 2.0, theta,
                      math.hypot(x1 - x0, y1 - y0), line.thickness * scale)


def box_endpoints(cx: float, cy: float, theta: float,
                  length: float) -> Tuple[Point, Point]:
    """Return the two ends of a rotated box's long axis."""
    dx = math.cos(theta) * length / 2.0
    dy = math.sin(theta) * length / 2.0
    return (cx - dx, cy - dy), (cx + dx, cy + dy)


def axis_error_deg(dx: float, dy: float) -> float:
    """Angle in degrees between a direction and the nearest grid axis (0-45)."""
    a = math.degrees(math.atan2(dy, dx)) % 90.0
    return min(a, 90.0 - a)
