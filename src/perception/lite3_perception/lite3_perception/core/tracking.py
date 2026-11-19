"""
Detection persistence and association, per camera, in image space.

Spec sections 10.4 and 10.6. ROS-free. A track follows one physical object
of one class across frames of one camera by box overlap. A detection is
persistent when its track was seen in at least persist_frames frames within
persist_window_s. Track IDs are stable and unique within a Tracker, and are
what the reporter uses for hint IDs (P6).
"""

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Sequence, Tuple

from lite3_perception.core.geometry import Box


def iou(a: Box, b: Box) -> float:
    """Intersection over union of two boxes."""
    ix = min(a.cx + a.w / 2, b.cx + b.w / 2) - max(a.cx - a.w / 2,
                                                   b.cx - b.w / 2)
    iy = min(a.cy + a.h / 2, b.cy + b.h / 2) - max(a.cy - a.h / 2,
                                                   b.cy - b.h / 2)
    if ix <= 0 or iy <= 0:
        return 0.0
    inter = ix * iy
    union = a.w * a.h + b.w * b.h - inter
    return inter / union if union > 0 else 0.0


@dataclass
class Track:
    """One object of one class seen by one camera."""

    track_id: int
    class_name: str
    box: Box
    hits: Deque[float] = field(default_factory=deque)

    @property
    def last_stamp(self) -> float:
        """Stamp of the newest frame that saw the object."""
        return self.hits[-1]


@dataclass(frozen=True)
class Assignment:
    """Track of one input detection."""

    track_id: int
    persistent: bool


class Tracker:
    """Greedy IoU association of detections to tracks, one camera."""

    def __init__(self, iou_threshold: float, persist_frames: int,
                 persist_window_s: float, max_age_s: float,
                 first_id: int = 1) -> None:
        """Set the association and persistence rules."""
        self._iou_threshold = iou_threshold
        self._persist_frames = persist_frames
        self._persist_window_s = persist_window_s
        self._max_age_s = max_age_s
        self._next_id = first_id
        self._tracks: List[Track] = []
        self._last_stamp = float('-inf')

    @property
    def tracks(self) -> List[Track]:
        """Live tracks."""
        return list(self._tracks)

    def update(self, stamp: float,
               detections: Sequence[Tuple[str, Box]]) -> List[Assignment]:
        """
        Associate one frame's detections (class, box) with tracks.

        Returns one Assignment per detection, in input order. A stamp that
        goes backwards (bag loop) drops all tracks first.
        """
        if stamp < self._last_stamp:
            self._tracks.clear()
        self._last_stamp = stamp
        self._tracks = [t for t in self._tracks
                        if stamp - t.last_stamp <= self._max_age_s]

        pairs = []
        for di, (cls, box) in enumerate(detections):
            for ti, track in enumerate(self._tracks):
                if track.class_name != cls:
                    continue
                overlap = iou(box, track.box)
                if overlap >= self._iou_threshold:
                    pairs.append((overlap, di, ti))
        pairs.sort(reverse=True)

        matched_tracks = {}
        used_tracks = set()
        for _, di, ti in pairs:
            if di in matched_tracks or ti in used_tracks:
                continue
            matched_tracks[di] = ti
            used_tracks.add(ti)

        result = []
        for di, (cls, box) in enumerate(detections):
            if di in matched_tracks:
                track = self._tracks[matched_tracks[di]]
                track.box = box
            else:
                track = Track(self._next_id, cls, box)
                self._next_id += 1
                self._tracks.append(track)
            track.hits.append(stamp)
            while stamp - track.hits[0] > self._persist_window_s:
                track.hits.popleft()
            result.append(Assignment(
                track.track_id, len(track.hits) >= self._persist_frames))
        return result
