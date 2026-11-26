"""
Scene queries targeted at survivor and QR cells (plan P9b, 2026-11-27).

ROS-free. Owner's rule: a cell holding a survivor or a QR code always
holds a scene. When the detector places one in a cell whose scene is not
known, one scene-box query goes to the buffered frame, of any camera,
that best looks at that cell. TargetBook decides whether a cell may get
another query; choose_view picks the frame.
"""

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

Cell = Tuple[int, int]


@dataclass(frozen=True)
class View:
    """One buffered frame with its camera's arena pose at the frame stamp."""

    camera: str
    stamp: float
    x: float
    y: float
    yaw: float                         # optical axis, radians
    hfov_deg: float


def view_offset(view: View, cell: Cell, pitch: float, fov_frac: float,
                min_range_m: float, max_range_m: float) -> Optional[float]:
    """
    How far off the optical axis the cell's centre is, or None if unusable.

    The result is the angle as a fraction of half the HFOV (0 = dead
    centre). Unusable: the camera inside the cell, the centre nearer than
    min_range_m or farther than max_range_m, or outside fov_frac of half
    the HFOV.
    """
    if (round(view.x / pitch), round(view.y / pitch)) == tuple(cell):
        return None
    cx, cy = cell[0] * pitch, cell[1] * pitch
    dist = math.hypot(cx - view.x, cy - view.y)
    if dist < min_range_m or dist > max_range_m:
        return None
    off = math.atan2(cy - view.y, cx - view.x) - view.yaw
    off = abs((off + math.pi) % (2.0 * math.pi) - math.pi)
    frac = off / math.radians(view.hfov_deg / 2.0)
    return frac if frac <= fov_frac else None


def choose_view(views: Sequence[View], cell: Cell, pitch: float,
                anchor_camera: str, fov_frac: float = 0.8,
                min_range_m: float = 0.7, max_range_m: float = 3.0,
                prefer_other_margin: float = 0.1) -> Optional[View]:
    """
    Return the view that best looks at the cell, or None.

    Best = smallest offset; a camera other than the anchor's (the one that
    saw the survivor or code) wins when within prefer_other_margin of the
    best, for a second viewpoint (owner, 2026-11-27).
    """
    scored = [(o, v) for v in views
              if (o := view_offset(v, cell, pitch, fov_frac, min_range_m,
                                   max_range_m)) is not None]
    if not scored:
        return None
    best_off, best = min(scored, key=lambda s: (s[0], -s[1].stamp))
    others = [(o, v) for o, v in scored if v.camera != anchor_camera]
    if others:
        o, v = min(others, key=lambda s: (s[0], -s[1].stamp))
        if o <= best_off + prefer_other_margin:
            return v
    return best


class TargetBook:
    """Targeted queries sent per cell: at most max_per_cell, min_gap_s apart."""

    def __init__(self, max_per_cell: int = 2, min_gap_s: float = 4.0) -> None:
        """Start with no query sent."""
        self.max_per_cell = max_per_cell
        self.min_gap_s = min_gap_s
        self._sent: Dict[Cell, List[float]] = {}

    def due(self, cell: Cell, now: float, scene_known: bool) -> bool:
        """Whether the cell may get a targeted query now."""
        if scene_known:
            return False
        sent = self._sent.get(tuple(cell), [])
        return len(sent) < self.max_per_cell and \
            (not sent or now - sent[-1] >= self.min_gap_s)

    def sent(self, cell: Cell, now: float) -> None:
        """Record a targeted query for the cell."""
        self._sent.setdefault(tuple(cell), []).append(now)

    def count(self, cell: Cell) -> int:
        """Targeted queries sent for the cell."""
        return len(self._sent.get(tuple(cell), []))
