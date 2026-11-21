"""
Task candidates, assignment and the submit and overwrite rules (spec 11).

ROS-free. TaskBook.decide() looks at the cell map and the QR tally and
returns the submissions to send now:
  - none submitted yet: the best candidate once it reaches
    submit_threshold;
  - already submitted: a different candidate only when it leads the
    submitted one, scored now, by overwrite_margin (a tie keeps the
    submitted one). A submitted hypothesis that no longer exists (its
    cell's scene was re-resolved) scores 0, so its changed version
    replaces it once it has overwrite_margin of support;
  - on FINISHING, a task with no submission gets its best candidate if it
    reaches finishing_min_score.
"""

from collections import Counter
from dataclasses import dataclass
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

from lite3_perception.core.cell_map import CellMap, NONE_SCENE
from lite3_perception.core.competition import Competition
from lite3_perception.core.qr_text import is_message, scene_in_message

Cell = Tuple[int, int]


@dataclass(frozen=True)
class Candidate:
    """One hypothesis for a task."""

    task_id: str
    task_type: str
    scene_type: str = ''
    label: str = ''
    cell: Optional[Cell] = None
    message: str = ''
    score: float = 0.0

    @property
    def key(self) -> Tuple:
        """Return what the submission says, without the score."""
        return (self.scene_type, self.label, self.cell, self.message)

    def pos(self, pitch: float) -> Optional[Tuple[float, float]]:
        """Cell centre in arena, 2 decimals (11.2); None without a cell."""
        if self.cell is None:
            return None
        return (round(self.cell[0] * pitch, 2), round(self.cell[1] * pitch, 2))


class QrTally:
    """
    Decoded QR texts, counted; first decoded wins ties.

    With synonyms given, only texts that read as messages (is_message) are
    answers; other texts (stray codes) are counted but never best().
    """

    def __init__(self, synonyms: Optional[Mapping[str, Sequence[str]]] = None,
                 min_words: int = 3) -> None:
        """Start empty."""
        self.counts: Counter = Counter()
        self._order: List[str] = []
        self._synonyms = synonyms
        self._min_words = min_words

    def answers(self) -> List[str]:
        """Texts that may answer the QR task, in first-decoded order."""
        if self._synonyms is None:
            return list(self._order)
        return [t for t in self._order
                if is_message(t, self._synonyms, self._min_words)]

    def add(self, text: str) -> None:
        """Count one decode."""
        if text not in self.counts:
            self._order.append(text)
        self.counts[text] += 1

    def best(self) -> Optional[Tuple[str, int]]:
        """(text, count) of the most decoded answer text, or None."""
        texts = self.answers()
        if not texts:
            return None
        text = max(texts, key=lambda t: (self.counts[t],
                                         -self._order.index(t)))
        return text, self.counts[text]

    def first_scene(self, synonyms: Mapping[str, Sequence[str]]
                    ) -> Optional[str]:
        """Scene named by the first decoded text that names one."""
        for text in self._order:
            scene = scene_in_message(text, synonyms)
            if scene:
                return scene
        return None


class TaskBook:
    """State of every task: candidates and what was submitted."""

    def __init__(self, competition: Competition, item_min_score: float,
                 submit_threshold: float, overwrite_margin: float,
                 finishing_min_score: float,
                 survivor_tasks_distinct_cells: bool = True) -> None:
        """Set the rules; tasks come from competition.yaml in YAML order."""
        self.comp = competition
        self.item_min = item_min_score
        self.threshold = submit_threshold
        self.margin = overwrite_margin
        self.finishing_min = finishing_min_score
        self.distinct = survivor_tasks_distinct_cells
        self.submitted: Dict[str, Candidate] = {}

    # Hypotheses ----------------------------------------------------------

    def _items(self, cmap: CellMap, task, min_score: float,
               finishing: bool = False) -> List[Candidate]:
        out = []
        for cell in cmap.scene_cells(finishing):
            scene = cmap.scene(cell, finishing)
            if task.scene_type and task.scene_type != scene:
                continue
            score = cmap.item_score(cell, task.label)
            if score >= min_score and score > 0:
                out.append(Candidate(task.task_id, task.task_type, scene,
                                     task.label, cell, '', score))
        return out

    def _survivor_target(self, task, qr: QrTally) -> Optional[str]:
        """Scene a survivor task looks for: a name, 'any', or None (wait)."""
        if task.scene_type != 'from_qr':
            return task.scene_type
        scene = qr.first_scene(self.comp.scene_synonyms)
        if scene:
            return scene
        return 'any' if task.fallback == 'any' else None

    def _survivors(self, cmap: CellMap, task, target: str, min_score: float,
                   taken: set, finishing: bool = False) -> List[Candidate]:
        out = []
        for cell in cmap.scene_cells(finishing):
            if self.distinct and cell in taken:
                continue
            scene = cmap.scene(cell, finishing)
            if target != 'any' and scene != target:
                continue
            score = cmap.survivor_score(cell)
            if score >= min_score and score > 0:
                out.append(Candidate(task.task_id, task.task_type, scene, '',
                                     cell, '', score))
        return out

    def hypotheses(self, cmap: CellMap, qr: QrTally, min_score: float,
                   finishing: bool = False) -> Dict[str, List[Candidate]]:
        """
        Every hypothesis per task at or above min_score, best first.

        finishing: cells whose scene lacks only the query count also count.
        """
        out: Dict[str, List[Candidate]] = {}
        taken: set = set()
        for task in self.comp.tasks:
            kind = task.task_type
            if kind in ('object', 'hazard'):
                hyps = self._items(cmap, task, min_score, finishing)
            elif kind == 'survivor':
                target = self._survivor_target(task, qr)
                hyps = [] if target is None else self._survivors(
                    cmap, task, target, min_score, taken, finishing)
            elif kind == 'qr':
                best = qr.best()
                hyps = [] if best is None or best[1] < min_score else [
                    Candidate(task.task_id, kind, message=best[0],
                              score=float(best[1]))]
            else:
                hyps = []
            hyps.sort(key=lambda c: (-c.score, c.cell or (0, 0)))
            out[task.task_id] = hyps
            if kind == 'survivor':
                chosen = self.submitted.get(task.task_id) or (
                    hyps[0] if hyps else None)
                if chosen is not None and chosen.cell is not None:
                    taken.add(chosen.cell)
        return out

    def _score_now(self, cmap: CellMap, qr: QrTally, sub: Candidate) -> float:
        """Return the support of a submitted hypothesis now; 0 if gone."""
        if sub.task_type == 'qr':
            return float(qr.counts[sub.message])
        if sub.cell is None or cmap.resolved(sub.cell) != sub.scene_type \
                or sub.scene_type == NONE_SCENE:
            return 0.0
        if sub.task_type == 'survivor':
            return cmap.survivor_score(sub.cell)
        return cmap.item_score(sub.cell, sub.label)

    # Decisions -----------------------------------------------------------

    def decide(self, cmap: CellMap, qr: QrTally, finishing: bool = False
               ) -> List[Candidate]:
        """Submissions to send now, in task order; records them."""
        out = []
        floor = min(self.item_min, self.finishing_min) if finishing \
            else self.item_min
        hyps = self.hypotheses(cmap, qr, floor, finishing)
        for task in self.comp.tasks:
            best = hyps[task.task_id][0] if hyps[task.task_id] else None
            sub = self.submitted.get(task.task_id)
            if best is None:
                continue
            if sub is None:
                need = self.finishing_min if finishing else self.threshold
                if best.score >= need:
                    out.append(best)
                continue
            if best.key == sub.key:
                continue
            if best.score >= self._score_now(cmap, qr, sub) + self.margin:
                out.append(best)
        for c in out:
            self.submitted[c.task_id] = c
        return out

    def candidate(self, cmap: CellMap, qr: QrTally, task_id: str
                  ) -> Optional[Candidate]:
        """Return the best hypothesis of a task (for the debug display)."""
        hyps = self.hypotheses(cmap, qr, 0.0).get(task_id, [])
        return hyps[0] if hyps else None
