"""
Per-cell votes and scene resolution (spec 10.4, 10.5).

ROS-free. Each cell keeps scores for scenes, object and hazard labels, and
survivors. VLM votes count once per backend per request, local survivor
votes once per pass (or per viewpoint moved min_viewpoint_change_m within a
pass). A cell's scene is resolved when its top score reaches
scene_min_score, is strictly above the second, and its votes come from at
least scene_min_requests different queries (both backends answering one
mosaic see the same views, so they count as one); once resolved it changes
only when a challenger leads it by overwrite_margin and meets the same
query count. leading() gives the best scene without the query count, for
final submissions.

With scene_source 'boxes' (10.9), scenes come from scene-box votes
instead: each located box counts once per frame for the cell it is in,
and scenes are assigned over the whole arena, each scene type to at most
one cell (scene_boxes.resolve, greedy). leading() is then that
assignment, so a cell can lose its scene when another cell overtakes it;
resolved() is the assigned scene once it has box_confirm_frames votes in
that cell (far views can lead a neighbour of the true cell for a while
before the true cell overtakes it). Box labels add to the cell's item and
survivor scores (w_box) in both modes.
"""

import math
from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Set, Tuple

from lite3_perception.core import scene_boxes as sb

Cell = Tuple[int, int]
NONE_SCENE = 'none'
SCENE_SOURCES = ('cells', 'boxes')
SURVIVOR = 'survivor'


@dataclass
class CellState:
    """Evidence for one cell."""

    scenes: Counter = field(default_factory=Counter)
    items: Counter = field(default_factory=Counter)     # object/hazard labels
    survivor: float = 0.0
    qr: float = 0.0                                      # VLM qr_visible votes
    resolved: Optional[str] = None
    requests: Set[Tuple[str, int]] = field(default_factory=set)
    scene_requests: Dict[str, Set[int]] = field(default_factory=dict)
    viewpoints: Dict[int, List[Tuple[float, float]]] = field(
        default_factory=dict)                            # pass -> counted xy


@dataclass(frozen=True)
class Vote:
    """One VLM answer, as it counts for a cell."""

    scene_type: str
    object_labels: Sequence[str]
    hazard_labels: Sequence[str]
    printed_person_visible: bool
    confidence: float
    qr_visible: bool = False


class CellMap:
    """Evidence and resolved scenes of every cell seen so far."""

    def __init__(self, weights: Dict[str, float], w_local_survivor: float,
                 vlm_min_conf: float, scene_min_score: float,
                 overwrite_margin: float, min_viewpoint_change_m: float,
                 scene_min_requests: int = 1, scene_source: str = 'cells',
                 w_box: float = 0.0, box_min_frames: int = 1,
                 box_min_views: int = 1, box_view_sep_m: float = 0.0,
                 box_confirm_frames: int = 1) -> None:
        """Set the weights (per backend) and thresholds."""
        if scene_source not in SCENE_SOURCES:
            raise ValueError(f'scene_source must be one of {SCENE_SOURCES}')
        self.source = scene_source
        self.w_box = w_box
        self.box_min_frames = box_min_frames
        self.box_min_views = box_min_views
        self.box_view_sep = box_view_sep_m
        self.box_confirm = box_confirm_frames
        self.boxes: Dict[Cell, sb.CellEvidence] = {}
        self._box_seen: Set[tuple] = set()
        self._assigned: Dict[Cell, str] = {}
        self.weights = dict(weights)
        self.w_local = w_local_survivor
        self.min_conf = vlm_min_conf
        self.scene_min = scene_min_score
        self.margin = overwrite_margin
        self.min_move = min_viewpoint_change_m
        self.min_requests = scene_min_requests
        self.cells: Dict[Cell, CellState] = {}

    def cell(self, cell: Cell) -> CellState:
        """Return the state of a cell, created empty on first use."""
        return self.cells.setdefault(tuple(cell), CellState())

    def add_vlm(self, cell: Cell, backend: str, request_id: int,
                vote: Vote) -> bool:
        """
        Count one successful VLM answer; return True if it counted.

        Ignored below vlm_min_conf, for an unknown backend, or when this
        backend's answer to this request was already counted.
        """
        weight = self.weights.get(backend)
        if weight is None or vote.confidence < self.min_conf:
            return False
        state = self.cell(cell)
        key = (backend, request_id)
        if key in state.requests:
            return False
        state.requests.add(key)
        state.scenes[vote.scene_type] += weight
        state.scene_requests.setdefault(vote.scene_type, set()).add(
            request_id)
        for label in set(vote.object_labels) | set(vote.hazard_labels):
            state.items[label] += weight
        if vote.printed_person_visible:
            state.survivor += weight
        if vote.qr_visible:
            state.qr += weight
        self._resolve(state)
        return True

    def add_local_survivor(self, cell: Cell, pass_id: int,
                           robot_xy: Tuple[float, float]) -> bool:
        """
        Count a persistent, valid survivor detection placed in the cell.

        Once per pass of the robot; again within a pass only after the
        robot moved min_viewpoint_change_m from every counted viewpoint.
        """
        state = self.cell(cell)
        seen = state.viewpoints.setdefault(pass_id, [])
        if any(math.dist(robot_xy, p) < self.min_move for p in seen):
            return False
        seen.append(tuple(robot_xy))
        state.survivor += self.w_local
        return True

    def add_box(self, cell: Cell, frame_key: tuple, scene: str,
                labels: Sequence[str],
                camera_xy: Tuple[float, float]) -> bool:
        """
        Count one located scene box; return True if anything counted.

        One frame counts each scene and each label at most once per cell.
        labels: object or hazard labels, or 'survivor' for a printed person.
        """
        cell = tuple(cell)
        ev = self.boxes.setdefault(cell, sb.CellEvidence())
        state = self.cell(cell)
        counted = False
        if scene and (frame_key, cell, 's', scene) not in self._box_seen:
            self._box_seen.add((frame_key, cell, 's', scene))
            ev.scenes[scene] += 1
            ev.views[scene].append(tuple(camera_xy[:2]))
            counted = True
        for label in labels:
            if (frame_key, cell, 'l', label) in self._box_seen:
                continue
            self._box_seen.add((frame_key, cell, 'l', label))
            ev.labels[label] += 1
            if label == SURVIVOR:
                state.survivor += self.w_box
            else:
                state.items[label] += self.w_box
            counted = True
        if counted and self.source == 'boxes':
            self._assigned = sb.resolve(
                self.boxes, self.box_min_frames, self.box_min_views,
                self.box_view_sep, 'greedy', self._assigned)
        return counted

    def assignment(self) -> Dict[Cell, str]:
        """Return the box scenes per cell; empty with scene_source cells."""
        return dict(self._assigned)

    def _leader(self, state: CellState) -> Optional[str]:
        """Top scene at scene_min_score and strictly above the second."""
        ranked = state.scenes.most_common()
        if not ranked:
            return None
        top, score = ranked[0]
        # Several scenes can share the top score; most_common breaks ties
        # by insertion order, so test strictly against the runner-up.
        second = ranked[1][1] if len(ranked) > 1 else 0.0
        return top if score >= self.scene_min and score > second else None

    def _enough_queries(self, state: CellState, scene: str) -> bool:
        return len(state.scene_requests.get(scene, ())) >= self.min_requests

    def _resolve(self, state: CellState) -> None:
        if state.resolved is None:
            top = self._leader(state)
            if top is not None and self._enough_queries(state, top):
                state.resolved = top
            return
        top, score = state.scenes.most_common(1)[0]
        current = state.scenes[state.resolved]
        if top != state.resolved and score >= current + self.margin \
                and self._enough_queries(state, top):
            state.resolved = top

    def resolved(self, cell: Cell) -> Optional[str]:
        """Return the resolved scene of a cell, or None."""
        if self.source == 'boxes':
            scene = self._assigned.get(tuple(cell))
            if scene and self.boxes[tuple(cell)].scenes[scene] \
                    >= self.box_confirm:
                return scene
            return None
        state = self.cells.get(tuple(cell))
        return None if state is None else state.resolved

    def scene_known(self, cell: Cell) -> Optional[str]:
        """
        Return a scene the cell probably has, or None.

        Looser than leading(): the resolved scene, else the assigned box
        scene, else the top scene named by any counted VLM answer ('none'
        does not count). Enough to stop asking for more views of the cell
        (10.7), not to submit it.
        """
        cell = tuple(cell)
        scene = self.resolved(cell) or self._assigned.get(cell)
        if scene:
            return scene
        state = self.cells.get(cell)
        if state is None:
            return None
        named = [(s, n) for s, n in state.scenes.most_common()
                 if s != NONE_SCENE and n > 0]
        return named[0][0] if named else None

    def leading(self, cell: Cell) -> Optional[str]:
        """Return the resolved scene, else the leading one without the query count."""
        if self.source == 'boxes':
            return self._assigned.get(tuple(cell))
        state = self.cells.get(tuple(cell))
        if state is None:
            return None
        return state.resolved or self._leader(state)

    def item_score(self, cell: Cell, label: str) -> float:
        """Votes for an object or hazard label in a cell."""
        state = self.cells.get(tuple(cell))
        return 0.0 if state is None else float(state.items[label])

    def survivor_score(self, cell: Cell) -> float:
        """Survivor votes in a cell."""
        state = self.cells.get(tuple(cell))
        return 0.0 if state is None else state.survivor

    def qr_score(self, cell: Cell) -> float:
        """VLM votes that a QR code is visible in the cell."""
        state = self.cells.get(tuple(cell))
        return 0.0 if state is None else state.qr

    def has_item_votes(self, cell: Cell) -> bool:
        """Whether a cell holds survivor, object or hazard votes."""
        state = self.cells.get(tuple(cell))
        return state is not None and (state.survivor > 0
                                      or sum(state.items.values()) > 0)

    def scene_cells(self, finishing: bool = False) -> List[Cell]:
        """
        Cells with a resolved scene other than none, sorted.

        finishing: also cells whose leading scene lacks only the query
        count.
        """
        out = []
        for c in set(self.cells) | set(self._assigned):
            scene = self.leading(c) if finishing else self.resolved(c)
            if scene and scene != NONE_SCENE:
                out.append(c)
        return sorted(out)

    def scene(self, cell: Cell, finishing: bool = False) -> Optional[str]:
        """Return resolved(), or leading() when finishing."""
        return self.leading(cell) if finishing else self.resolved(cell)
