"""
Score a bag replay's located detections against truth.yaml (P2 H2, H3).

ROS-free. The replay (lite3_perception/replay.py) records every
LocatedDetection as a Record; this module tracks them per camera with the
reporter's persistence rules, as the reporter will, and checks the survivor
stops (H2) and people stops (H3) of a Truth.

A track's cell is the most common target cell (margin bias, then snap,
spec 8.1) over its positioned, valid detections inside the stop. A track
counts (is_valid) when it has at least one such detection, as the reporter
votes per detection.
"""

import math
from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from lite3_perception.core.cells import point_target_cell
from lite3_perception.core.geometry import Box
from lite3_perception.core.tracking import Tracker
from lite3_perception.core.truth import Stop, Truth

Cell = Tuple[int, int]


@dataclass(frozen=True)
class Record:
    """One LocatedDetection, as plain values."""

    t: float                      # image stamp, bag seconds
    camera: str
    class_name: str
    box: Tuple[float, float, float, float]     # cx, cy, w, h (pixels)
    has_position: bool
    position: Tuple[float, float, float]
    camera_position: Tuple[float, float, float]
    range_m: float
    valid: bool
    reject_reason: str = ''
    top_height_m: float = float('nan')
    score: float = float('nan')   # caches before 2026-11-24 15:00: NaN
    floor: Optional[Tuple[float, float, float]] = None   # floor-ray hit
    floor_yaw: float = float('nan')   # floor lines (final_tape), arena rad


@dataclass
class TrackSummary:
    """One persistent track's detections inside one stop."""

    camera: str
    track_id: int
    class_name: str
    detections: int = 0
    positioned: int = 0
    valid: int = 0
    cells: Counter = field(default_factory=Counter)
    ranges: List[float] = field(default_factory=list)
    positions: List[Tuple[float, float]] = field(default_factory=list)
    reasons: Counter = field(default_factory=Counter)

    @property
    def votes(self) -> int:
        """Return how many survivor votes it casts: valid, positioned dets."""
        return len(self.positions)

    @property
    def is_valid(self) -> bool:
        """
        Return True if the track casts at least one survivor vote.

        The reporter votes per detection that is valid and positioned
        (reporter_node._on_located), so a track counts for H2 and H3 when
        it has one such detection; a valid detection without a position
        casts no vote (owner decision 2026-11-24, was "most detections
        valid").
        """
        return self.votes > 0

    @property
    def cell(self) -> Optional[Cell]:
        """Most common target cell of its valid positioned detections."""
        return self.cells.most_common(1)[0][0] if self.cells else None

    @property
    def range_m(self) -> float:
        """Median horizontal range; NaN if never positioned."""
        if not self.ranges:
            return math.nan
        values = sorted(self.ranges)
        return values[len(values) // 2]

    @property
    def xy(self) -> Optional[Tuple[float, float]]:
        """Median position of its valid positioned detections."""
        if not self.positions:
            return None
        xs = sorted(p[0] for p in self.positions)
        ys = sorted(p[1] for p in self.positions)
        return xs[len(xs) // 2], ys[len(ys) // 2]


def persistent_tracks(records: Sequence[Record], tracking: Dict,
                      stop: Stop, pitch: float, threshold_m: float,
                      bias_m: float, class_name: str = 'survivor'
                      ) -> List[TrackSummary]:
    """
    Summarise persistent class_name tracks with detections in the stop.

    Tracking runs over all records (time order) so that tracks started
    before the stop keep their persistence, but only detections stamped in
    the stop are summarised.
    """
    trackers: Dict[str, Tracker] = {}
    summaries: Dict[Tuple[str, int], TrackSummary] = {}
    frames: Dict[Tuple[str, float], List[Record]] = {}
    for r in records:
        if r.t > stop.t[1]:
            break
        frames.setdefault((r.camera, r.t), []).append(r)
    for (camera, t), dets in sorted(frames.items(), key=lambda kv: kv[0][1]):
        tracker = trackers.setdefault(camera, Tracker(**tracking))
        assigned = tracker.update(t, [(d.class_name, Box(*d.box))
                                      for d in dets])
        if t < stop.t[0]:
            continue
        for d, a in zip(dets, assigned):
            if not a.persistent or d.class_name != class_name:
                continue
            s = summaries.setdefault((camera, a.track_id), TrackSummary(
                camera, a.track_id, d.class_name))
            s.detections += 1
            s.valid += int(d.valid)
            if not d.valid:
                s.reasons[d.reject_reason] += 1
            if d.has_position:
                s.positioned += 1
                if d.valid:
                    s.cells[point_target_cell(d.position, d.camera_position,
                                              pitch, threshold_m,
                                              bias_m)] += 1
                    s.positions.append(d.position[:2])
                    s.ranges.append(d.range_m)
    return sorted(summaries.values(), key=lambda s: (s.camera, s.track_id))


@dataclass
class PrintResult:
    """H2: one print in view at one survivor stop."""

    stop_t: Tuple[float, float]
    print_id: str
    camera: str
    true_cell: Cell
    found: bool
    track_cells: List[Optional[Cell]]
    note: str = ''


def survivor_cells(truth: Truth, records: Sequence[Record], tracking: Dict,
                   pitch: float, threshold_m: float, bias_m: float
                   ) -> List[PrintResult]:
    """H2: for each print in view at each survivor stop, a matching track."""
    out = []
    for stop in truth.stops_of('survivor'):
        if not truth.pose_valid(stop.t[1]):
            continue
        tracks = persistent_tracks(records, tracking, stop, pitch,
                                   threshold_m, bias_m)
        for seen in stop.in_view:
            item = truth.items[seen.id]
            if item['list'] != 'prints':
                continue
            cell = tuple(item['cell'])
            mine = [t for t in tracks if t.camera == seen.camera
                    and t.is_valid]
            found = any(t.cell == cell for t in mine)
            out.append(PrintResult(stop.t, seen.id, seen.camera, cell, found,
                                   [t.cell for t in mine]))
    return out


@dataclass
class PeopleResult:
    """H3: one people stop."""

    stop_t: Tuple[float, float]
    false_tracks: List[TrackSummary]      # valid tracks matching no print
    missed_prints: List[str]              # prints at 0.5-3 m without a track
    unchecked_prints: List[str]           # prints in view without a distance
    tracks: List[TrackSummary]


def people_outside(truth: Truth, records: Sequence[Record], tracking: Dict,
                   pitch: float, threshold_m: float, bias_m: float,
                   range_tol_m: float = 0.3) -> List[PeopleResult]:
    """
    H3: at each people stop, valid tracks must all be prints in view.

    A valid track matches a print seen by the same camera whose true
    distance is within range_tol_m of the track's median range. A print
    without a distance matches any valid track on its camera, and is listed
    as unchecked: the gate needs the distances.
    """
    out = []
    for stop in truth.stops_of('people'):
        if not truth.pose_valid(stop.t[1]):
            continue
        tracks = persistent_tracks(records, tracking, stop, pitch,
                                   threshold_m, bias_m)
        prints = [s for s in stop.in_view
                  if truth.items[s.id]['list'] == 'prints']
        false, matched = [], set()
        for t in tracks:
            if not t.is_valid:
                continue
            hits = [p for p in prints if p.camera == t.camera and (
                p.distance_m is None or (not math.isnan(t.range_m) and abs(
                    t.range_m - p.distance_m) <= range_tol_m))]
            if hits:
                matched.update(p.id + '@' + p.camera for p in hits)
            else:
                false.append(t)
        missed = [p.id + '@' + p.camera for p in prints
                  if p.distance_m is not None and 0.5 <= p.distance_m <= 3.0
                  and p.id + '@' + p.camera not in matched]
        unchecked = [p.id + '@' + p.camera for p in prints
                     if p.distance_m is None]
        out.append(PeopleResult(stop.t, false, missed, unchecked, tracks))
    return out


# QR stops (P3 Q3) ------------------------------------------------------------

@dataclass(frozen=True)
class QrRecord:
    """One QrDecode, as plain values."""

    t: float                      # image stamp, bag seconds
    camera: str
    text: str
    box: Tuple[float, float, float, float]


@dataclass
class QrSighting:
    """Q3: one code in view of one camera at one stop."""

    stop_t: Tuple[float, float]
    code_id: str
    camera: str
    size_cm: Optional[float]
    offset_m: Optional[float]     # None or 0: a centre stop
    decodes: int
    texts: Counter

    @property
    def centre(self) -> bool:
        """Return True for a stop at the cell centre: offset 0 or none."""
        return not self.offset_m

    @property
    def found(self) -> bool:
        """At least one decode of the true text."""
        return self.decodes > 0


def qr_stops(truth: Truth, records: Sequence[QrRecord]
             ) -> Tuple[List[QrSighting], Counter]:
    """
    Q3: decodes per code in view at each stop, and every wrong text.

    A sighting counts the decodes of the code's true text by its camera
    inside the stop. Wrong texts are decodes, anywhere in the bag, whose
    text is no code in truth.yaml.
    """
    texts = {i: it['text'] for i, it in truth.items.items()
             if it['list'] == 'qr_codes'}
    out = []
    for stop in truth.stops:
        for seen in stop.in_view:
            if seen.id not in texts:
                continue
            inside = [r for r in records if r.camera == seen.camera
                      and stop.t[0] <= r.t <= stop.t[1]]
            right = sum(1 for r in inside if r.text == texts[seen.id])
            size = stop.size_cm or truth.items[seen.id].get('size_cm')
            out.append(QrSighting(stop.t, seen.id, seen.camera, size,
                                  stop.offset_m, right,
                                  Counter(r.text for r in inside)))
    known = set(texts.values())
    wrong = Counter(r.text for r in records if r.text not in known)
    return out, wrong


# People sweep -------------------------------------------------------------

@dataclass
class SweepTrack:
    """One persistent survivor track over a sweep window."""

    camera: str
    track_id: int
    t_first: float
    t_last: float
    detections: int = 0
    valid: int = 0
    cells: Counter = field(default_factory=Counter)
    positions: List[Tuple[float, float]] = field(default_factory=list)
    ranges: List[float] = field(default_factory=list)
    tops: List[float] = field(default_factory=list)
    robot: List[Tuple[float, float]] = field(default_factory=list)
    best: Optional[Record] = None      # its largest valid positioned box
    print_id: Optional[str] = None     # the print it matched, if any

    @property
    def accepted(self) -> bool:
        """
        At least one valid, positioned detection: a survivor vote.

        The reporter votes per detection (valid and positioned), not per
        track, so one such detection is enough to put a survivor in a cell.
        """
        return bool(self.positions)

    @property
    def xy(self) -> Optional[Tuple[float, float]]:
        """Median position of its valid positioned detections."""
        return _median_xy(self.positions)

    @property
    def cell(self) -> Optional[Cell]:
        """Most common target cell of its valid positioned detections."""
        return self.cells.most_common(1)[0][0] if self.cells else None

    @property
    def robot_xy(self) -> Optional[Tuple[float, float]]:
        """Median camera position in arena while it was positioned."""
        return _median_xy(self.robot)

    @property
    def range_m(self) -> float:
        """Median horizontal range."""
        return _median(self.ranges)

    @property
    def top_height_m(self) -> float:
        """Median computed top height of its positioned detections."""
        return _median(self.tops)


def _median(values: Sequence[float]) -> float:
    values = sorted(v for v in values if not math.isnan(v))
    return values[len(values) // 2] if values else math.nan


def _median_xy(points: Sequence[Tuple[float, float]]
               ) -> Optional[Tuple[float, float]]:
    if not points:
        return None
    return _median([p[0] for p in points]), _median([p[1] for p in points])


def people_sweep(truth: Truth, records: Sequence[Record], tracking: Dict,
                 pitch: float, threshold_m: float, bias_m: float,
                 start: float, end: float, match_m: float = 0.5
                 ) -> List[SweepTrack]:
    """
    Track survivors over [start, end] and match them to the prints.

    A track the reporter would vote with (accepted: at least one valid,
    positioned detection) matches a print if its
    median position is within match_m of the print's xy, or, for a print
    without xy, if their cells agree. Accepted tracks that match no print are
    the candidates for the owner to label (person, unannotated print or
    other); records must be in time order.
    """
    prints = [it for it in truth.items.values() if it['list'] == 'prints']
    trackers: Dict[str, Tracker] = {}
    tracks: Dict[Tuple[str, int], SweepTrack] = {}
    frames: Dict[Tuple[str, float], List[Record]] = {}
    for r in records:
        if r.t > end:
            break
        frames.setdefault((r.camera, r.t), []).append(r)
    for (camera, t), dets in sorted(frames.items(), key=lambda kv: kv[0][1]):
        tracker = trackers.setdefault(camera, Tracker(**tracking))
        assigned = tracker.update(t, [(d.class_name, Box(*d.box))
                                      for d in dets])
        if t < start:
            continue
        for d, a in zip(dets, assigned):
            if not a.persistent or d.class_name != 'survivor':
                continue
            s = tracks.setdefault((camera, a.track_id),
                                  SweepTrack(camera, a.track_id, t, t))
            s.t_last = t
            s.detections += 1
            s.valid += int(d.valid)
            if not (d.valid and d.has_position):
                continue
            s.cells[point_target_cell(d.position, d.camera_position, pitch,
                                      threshold_m, bias_m)] += 1
            s.positions.append(tuple(d.position[:2]))
            s.ranges.append(d.range_m)
            s.tops.append(d.top_height_m)
            s.robot.append(tuple(d.camera_position[:2]))
            if s.best is None or d.box[2] * d.box[3] > \
                    s.best.box[2] * s.best.box[3]:
                s.best = d
    for s in tracks.values():
        if not s.accepted:
            continue
        for p in prints:
            xy = p.get('xy')
            near = (math.hypot(s.xy[0] - xy[0], s.xy[1] - xy[1]) <= match_m
                    if xy is not None else s.cell == tuple(p['cell']))
            if near:
                s.print_id = p['id']
                break
    return sorted(tracks.values(), key=lambda s: (s.t_first, s.camera))


# Hints (P8 gate) -----------------------------------------------------------

WALL_STEP = {'+x': (1, 0), '-x': (-1, 0), '+y': (0, 1), '-y': (0, -1)}


@dataclass(frozen=True)
class HintRecord:
    """One /perception/hints message, as plain values."""

    t: float                      # image stamp, bag seconds
    hint_id: int
    kind: str                     # curtain | stairs | uneven_terrain | slots
    near: Cell
    far: Cell
    confidence: float


@dataclass
class FeatureResult:
    """The hints that match one truth feature."""

    feature_id: str
    kind: str
    cells: Tuple[Cell, ...]       # its expected cell pairs, flattened
    hint_ids: Tuple[int, ...]
    orders: Tuple[Tuple[Cell, Cell], ...]   # (near, far) pairs seen

    @property
    def ok(self) -> bool:
        """Exactly one hint_id for the feature."""
        return len(self.hint_ids) == 1


def expected_pairs(feature: Dict) -> List[Tuple[Cell, Cell]]:
    """
    Return the (near, far) cell pairs a correct hint for a feature carries.

    Stairs and terrain: (cell, cell). A curtain on wall w of its cell:
    (cell, neighbour) from that side, (neighbour, cell) from the other.
    """
    cell = tuple(feature['cell'])
    if feature['kind'] != 'curtain':
        return [(cell, cell)]
    dx, dy = WALL_STEP[feature['wall']]
    other = (cell[0] + dx, cell[1] + dy)
    return [(cell, other), (other, cell)]


HINT_KIND = {'curtain': 'curtain', 'stairs': 'stairs',
             'terrain': 'uneven_terrain'}


def feature_hint_kind(feature: Dict) -> str:
    """Hint kind a truth feature gets: terrain noted 'slots' is slots (P8b)."""
    if feature['kind'] == 'terrain' and \
            str(feature.get('note', '')).strip().lower() == 'slots':
        return 'slots'
    return HINT_KIND[feature['kind']]


def hint_check(truth: Truth, hints: Sequence[HintRecord]
               ) -> Tuple[List[FeatureResult], List[HintRecord]]:
    """
    Match hints to the truth features, inside the truth's pose window.

    Returns one result per feature (its matching hint ids and the pair
    orders seen) and the hints that match no feature (false hints).
    """
    feats = [it for it in truth.items.values() if it['list'] == 'features'
             and (it['kind'] != 'curtain' or it.get('wall'))]
    valid = [h for h in hints if truth.pose_valid(h.t)]
    results, used = [], set()
    for f in feats:
        pairs = expected_pairs(f)
        kind = feature_hint_kind(f)
        match = [h for h in valid if h.kind == kind
                 and (h.near, h.far) in pairs]
        used.update(id(h) for h in match)
        results.append(FeatureResult(
            f['id'], kind, tuple(c for p in pairs for c in p),
            tuple(sorted({h.hint_id for h in match})),
            tuple(sorted({(h.near, h.far) for h in match}))))
    false = [h for h in valid if id(h) not in used]
    return results, false


def simulate_hints(records: Sequence[Record], hints, track_iou: float,
                   persist_frames: int, persist_window_s: float,
                   track_max_age_s: float) -> List[HintRecord]:
    """
    Run located records through the reporter's hint path, offline.

    As reporter_node: per camera, one frame's records go through a
    Tracker; persistent detections of a hint class go to hints (a
    HintTracker), whose output is returned as HintRecords. The frame stamp
    stands in for the node clock (the rate limit). Needs records with
    score and floor (caches from 2026-11-24 15:00).
    """
    from lite3_perception.core.hints import FeatureSighting, KINDS
    frames: Dict[Tuple[float, str], List[Record]] = {}
    for r in records:
        frames.setdefault((r.t, r.camera), []).append(r)
    trackers: Dict[str, Tracker] = {}
    out: List[HintRecord] = []
    for (t, camera), dets in sorted(frames.items()):
        tracker = trackers.setdefault(camera, Tracker(
            track_iou, persist_frames, persist_window_s, track_max_age_s))
        boxes = [(d.class_name, Box(*d.box)) for d in dets]
        for d, a in zip(dets, tracker.update(t, boxes)):
            if not a.persistent or d.class_name not in KINDS:
                continue
            h = hints.add(FeatureSighting(
                t, d.class_name, d.score,
                d.position if d.has_position else None, d.camera_position,
                d.floor, d.camera), t)
            if h is not None:
                out.append(HintRecord(h.stamp, h.hint_id, h.kind, h.near,
                                      h.far, h.confidence))
    return out
