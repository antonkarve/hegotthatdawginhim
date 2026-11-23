"""
Detector training labels (P8): VLM boxes to YOLO label lines and back.

ROS-free. Gemini returns boxes as box_2d = [ymin, xmin, ymax, xmax] scaled
to 0-1000 of the image; YOLO label files hold one line per box:
'<class index> <cx> <cy> <w> <h>', all normalised to 0-1.
"""

from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

SCALE = 1000.0


@dataclass(frozen=True)
class Label:
    """One box, normalised to 0-1 (YOLO convention)."""

    cls: str
    cx: float
    cy: float
    w: float
    h: float

    def corners(self) -> Tuple[float, float, float, float]:
        """(x1, y1, x2, y2), normalised."""
        return (self.cx - self.w / 2, self.cy - self.h / 2,
                self.cx + self.w / 2, self.cy + self.h / 2)


def from_box_2d(cls: str, box: Sequence[float],
                min_size: float = 0.004) -> Optional[Label]:
    """
    Convert one [ymin, xmin, ymax, xmax] 0-1000 box; None if unusable.

    Coordinates are clamped to the image; swapped corners are ordered; a
    box thinner than min_size (fraction of the image) on either axis is
    dropped.
    """
    if len(box) != 4:
        return None
    try:
        y1, x1, y2, x2 = (min(max(float(v) / SCALE, 0.0), 1.0) for v in box)
    except (TypeError, ValueError):
        return None
    x1, x2 = sorted((x1, x2))
    y1, y2 = sorted((y1, y2))
    if x2 - x1 < min_size or y2 - y1 < min_size:
        return None
    return Label(cls, (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1)


def to_yolo_lines(labels: Iterable[Label], classes: Sequence[str]) -> List[str]:
    """YOLO label lines; boxes of classes not in `classes` are dropped."""
    out = []
    for lab in labels:
        if lab.cls in classes:
            out.append(f'{classes.index(lab.cls)} {lab.cx:.6f} {lab.cy:.6f} '
                       f'{lab.w:.6f} {lab.h:.6f}')
    return out


def from_yolo_lines(lines: Iterable[str],
                    classes: Sequence[str]) -> List[Label]:
    """Parse YOLO label lines; malformed lines are skipped."""
    out = []
    for line in lines:
        parts = line.split()
        if len(parts) != 5:
            continue
        try:
            idx = int(parts[0])
            cx, cy, w, h = (float(p) for p in parts[1:])
        except ValueError:
            continue
        if 0 <= idx < len(classes):
            out.append(Label(classes[idx], cx, cy, w, h))
    return out


def iou(a: Label, b: Label) -> float:
    """Intersection over union of two normalised boxes."""
    ax1, ay1, ax2, ay2 = a.corners()
    bx1, by1, bx2, by2 = b.corners()
    iw = max(0.0, min(ax2, bx2) - max(ax1, bx1))
    ih = max(0.0, min(ay2, by2) - max(ay1, by1))
    inter = iw * ih
    union = a.w * a.h + b.w * b.h - inter
    return inter / union if union > 0 else 0.0
