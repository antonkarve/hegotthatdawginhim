"""
Per-cell votes and scene resolution (spec 10.4, 10.5).

ROS-free. Each cell keeps scores for scenes, object and hazard labels, and
survivors. VLM votes count once per backend per request, local survivor
votes once per pass (or per viewpoint moved min_viewpoint_change_m within a
pass). A cell's scene is resolved when its top score reaches
scene_min_score and is strictly above the second; once resolved it changes
only when a challenger leads it by overwrite_margin.
"""

import math
from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Set, Tuple

Cell = Tuple[int, int]
NONE_SCENE = 'none'


@dataclass
class CellState:
    """Evidence for one cell."""

    scenes: Counter = field(default_factory=Counter)
    items: Counter = field(default_factory=Counter)     # object/hazard labels
    survivor: float = 0.0
    resolved: Optional[str] = None
    requests: Set[Tuple[str, int]] = field(default_factory=set)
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


class CellMap:
    """Evidence and resolved scenes of every cell seen so far."""

    def __init__(self, weights: Dict[str, float], w_local_survivor: float,
                 vlm_min_conf: float, scene_min_score: float,
                 overwrite_margin: float, min_viewpoint_change_m: float
                 ) -> None:
        """Set the weights (per backend) and thresholds."""
        self.weights = dict(weights)
        self.w_local = w_local_survivor
        self.min_conf = vlm_min_conf
        self.scene_min = scene_min_score
        self.margin = overwrite_margin
        self.min_move = min_viewpoint_change_m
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
        for label in set(vote.object_labels) | set(vote.hazard_labels):
            state.items[label] += weight
        if vote.printed_person_visible:
            state.survivor += weight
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

    def _resolve(self, state: CellState) -> None:
        ranked = state.scenes.most_common()
        if not ranked:
            return
        top, score = ranked[0]
        # Several scenes can share the top score; most_common breaks ties
        # by insertion order, so test strictly against the runner-up.
        second = ranked[1][1] if len(ranked) > 1 else 0.0
        if state.resolved is None:
            if score >= self.scene_min and score > second:
                state.resolved = top
            return
        current = state.scenes[state.resolved]
        if top != state.resolved and score >= current + self.margin:
            state.resolved = top

    def resolved(self, cell: Cell) -> Optional[str]:
        """Return the resolved scene of a cell, or None."""
        state = self.cells.get(tuple(cell))
        return None if state is None else state.resolved

    def item_score(self, cell: Cell, label: str) -> float:
        """Votes for an object or hazard label in a cell."""
        state = self.cells.get(tuple(cell))
        return 0.0 if state is None else float(state.items[label])

    def survivor_score(self, cell: Cell) -> float:
        """Survivor votes in a cell."""
        state = self.cells.get(tuple(cell))
        return 0.0 if state is None else state.survivor

    def has_item_votes(self, cell: Cell) -> bool:
        """Whether a cell holds survivor, object or hazard votes."""
        state = self.cells.get(tuple(cell))
        return state is not None and (state.survivor > 0
                                      or sum(state.items.values()) > 0)

    def scene_cells(self) -> List[Cell]:
        """Cells with a resolved scene other than none, sorted."""
        return sorted(c for c, s in self.cells.items()
                      if s.resolved and s.resolved != NONE_SCENE)
