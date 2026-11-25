"""
Detector training labels (P8): VLM boxes to YOLO label lines and back.

ROS-free. Gemini returns boxes as box_2d = [ymin, xmin, ymax, xmax] scaled
to 0-1000 of the image; YOLO label files hold one line per box:
'<class index> <cx> <cy> <w> <h>', all normalised to 0-1.
"""

from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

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


@dataclass(frozen=True)
class ClassMetrics:
    """Detection metrics of one class over an image set."""

    cls: str
    truths: int
    ap50: float              # average precision at IoU 0.5 (all points)
    recall: float            # at the score threshold
    precision: float         # at the score threshold


def evaluate(truth: dict, preds: dict, classes: Sequence[str],
             score_threshold: float, iou_threshold: float = 0.5
             ) -> List[ClassMetrics]:
    """
    Per-class AP50 and recall/precision at score_threshold.

    truth: {image: [Label]}; preds: {image: [(Label, score)]}. A prediction
    is a true positive if it overlaps an unmatched truth box of its class by
    at least iou_threshold (greedy, highest score first). Images missing
    from preds count as having no predictions.
    """
    out = []
    for cls in classes:
        scored = []                          # (score, is_tp)
        n_truth = 0
        for image, gts in truth.items():
            gt = [g for g in gts if g.cls == cls]
            n_truth += len(gt)
            used = [False] * len(gt)
            ps = sorted(((p, s) for p, s in preds.get(image, [])
                         if p.cls == cls), key=lambda x: -x[1])
            for p, s in ps:
                best, best_i = 0.0, -1
                for i, g in enumerate(gt):
                    if not used[i]:
                        o = iou(p, g)
                        if o > best:
                            best, best_i = o, i
                if best >= iou_threshold:
                    used[best_i] = True
                    scored.append((s, True))
                else:
                    scored.append((s, False))
        scored.sort(key=lambda x: -x[0])
        tp = fp = 0
        points = []                          # (recall, precision)
        for s, ok in scored:
            tp += ok
            fp += not ok
            points.append((tp / n_truth if n_truth else 0.0, tp / (tp + fp)))
        ap = 0.0
        if n_truth:
            # All-point interpolation: precision envelope over recall steps.
            prev_r = 0.0
            for i, (r, _) in enumerate(points):
                p_env = max(pp for _, pp in points[i:])
                ap += (r - prev_r) * p_env
                prev_r = r
        above = [ok for s, ok in scored if s >= score_threshold]
        tp_t = sum(above)
        out.append(ClassMetrics(
            cls, n_truth, ap,
            tp_t / n_truth if n_truth else float('nan'),
            tp_t / len(above) if above else float('nan')))
    return out


def confusion(truth: dict, preds: dict, cls: str, score_threshold: float,
              iou_threshold: float = 0.5) -> Dict[str, int]:
    """
    Count what each truth box of cls was predicted as.

    For every truth box of cls, the prediction of any class at or above
    score_threshold that overlaps it most (at least iou_threshold) names
    it; 'missed' if there is none. Returns {class or 'missed': count}.
    """
    out: Dict[str, int] = {}
    for image, gts in truth.items():
        ps = [p for p, s in preds.get(image, []) if s >= score_threshold]
        for g in gts:
            if g.cls != cls:
                continue
            best, name = iou_threshold, 'missed'
            for p in ps:
                o = iou(p, g)
                if o >= best:
                    best, name = o, p.cls
            out[name] = out.get(name, 0) + 1
    return out


def terrain_relabel(geom: str, ask: str) -> Tuple[str, bool]:
    """
    Class of one uneven_terrain box from two sources (P8b task 6).

    geom: 'slots' or 'other' from the floor-ray cell against the truth's
    slots cell; 'none' (not on the floor) or '' (no pose or truth).
    ask: Gemini's 'slots', 'other' or 'unsure'; '' if not asked.
    Returns (class, needs_review). Agreement needs no review; every box
    Gemini calls slots without the geometry agreeing, every disagreement
    and every box with no usable answer goes to a human. On a disagreement
    the proposed class is Gemini's: on the 23 Nov walks the floor-ray cell
    was the wrong one in most disagreements checked (blocks next to the
    slots, PLAN_P8b task 6).
    """
    has_geom = geom in ('slots', 'other')
    if has_geom and ask == geom:
        return ('slots' if geom == 'slots' else 'uneven_terrain'), False
    if ask == 'slots':
        return 'slots', True
    if ask == 'other':
        return 'uneven_terrain', has_geom
    if geom == 'slots':
        return 'slots', True
    return 'uneven_terrain', True
