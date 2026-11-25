"""
Storing perception's hints (docs/SPEC.md 7.2 Hint, 7.3 hint rows).

ROS-free. Hints are merged by hint_id, keeping the newest camera-frame stamp.
A curtain hint is fresh while it is under curtain_max_age_s old by its stamp
(the camera frame time). Stairs hints are kept as candidates whatever their
age, since stairs do not move. Slots hints are terrain hints with their own
kind; a final boundary hint (the red tape across the final cell's opening)
names the final cell (near) and the cell beyond its opening (far), with the
measured tape midpoint as position (docs/SPEC.md 7.3, 2026-11-25).
"""

from dataclasses import dataclass
from typing import Dict, List, Tuple

KIND_UNKNOWN, KIND_CURTAIN, KIND_STAIRS, KIND_UNEVEN_TERRAIN = 0, 1, 2, 3
KIND_SLOTS, KIND_FINAL_BOUNDARY = 4, 5
ONE_CELL_KINDS = (KIND_STAIRS, KIND_UNEVEN_TERRAIN, KIND_SLOTS)
SIDE_KINDS = (KIND_CURTAIN, KIND_FINAL_BOUNDARY)


@dataclass(frozen=True)
class Hint:
    """A Hint message in plain types; positions in the arena frame."""

    hint_id: int
    kind: int
    near: Tuple[int, int]
    far: Tuple[int, int]
    position: Tuple[float, float]
    confidence: float
    stamp_s: float


def valid(h: Hint) -> str:
    """Return '' if the hint's cells fit its kind, else the reason."""
    dx, dy = abs(h.far[0] - h.near[0]), abs(h.far[1] - h.near[1])
    if h.kind in SIDE_KINDS:
        if dx + dy != 1:
            return ('curtain' if h.kind == KIND_CURTAIN else
                    'final boundary') + ' cells not adjacent'
    elif h.kind in ONE_CELL_KINDS:
        if dx or dy:
            return 'near and far differ for a one-cell feature'
    else:
        return f'unknown kind {h.kind}'
    if not 0.0 <= h.confidence <= 1.0:
        return 'confidence outside 0..1'
    return ''


class HintStore:
    """Hints by id, newest stamp wins."""

    def __init__(self, curtain_max_age_s: float) -> None:
        self._max_age = curtain_max_age_s
        self._by_id: Dict[int, Hint] = {}

    def add(self, h: Hint) -> str:
        """Store a hint; return 'new', 'updated', 'stale' or a rejection."""
        reason = valid(h)
        if reason:
            return reason
        old = self._by_id.get(h.hint_id)
        if old is not None and h.stamp_s < old.stamp_s:
            return 'stale'
        self._by_id[h.hint_id] = h
        return 'new' if old is None else 'updated'

    def fresh_curtains(self, now_s: float) -> List[Hint]:
        """Curtain hints whose camera frame is under the age limit."""
        return [h for h in self._by_id.values()
                if h.kind == KIND_CURTAIN and 0.0 <= now_s - h.stamp_s
                <= self._max_age]

    def stairs_candidates(self) -> List[Hint]:
        """All stairs hints, whatever their age."""
        return [h for h in self._by_id.values() if h.kind == KIND_STAIRS]

    def terrain_cells(self) -> List[Tuple[int, int]]:
        """Cells reported as uneven terrain or slots."""
        return sorted({h.near for h in self._by_id.values()
                       if h.kind in (KIND_UNEVEN_TERRAIN, KIND_SLOTS)})

    def __len__(self) -> int:
        """Return the number of stored features."""
        return len(self._by_id)
