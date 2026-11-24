"""
Task candidates, assignment and the submit and overwrite rules (spec 11).

ROS-free. TaskBook.decide() looks at the cell map and the QR tally and
returns the submissions to send now. A candidate is confirmed when its
cell's scene is resolved (CellMap: enough queries agree) and provisional
when the scene only leads without the query count; QR candidates are
always confirmed. With provisional submissions on, both kinds are
submitted as they come, because only the latest submission per task counts
and a wrong one scores the same as none.

The preferred candidate of a task is its best confirmed one, unless its
best provisional one leads that by overwrite_margin (a neighbour's scene
can leak into two queries too, and survivor or item votes then decide):
  - none submitted yet: the preferred candidate once it reaches
    submit_threshold;
  - already submitted, of the other kind: the preferred candidate at
    submit_threshold replaces it (it already won the comparison between
    kinds, which has no gap, so this cannot flip back and forth);
  - already submitted, of the same kind: a different candidate replaces
    it only when it leads it, scored now, by overwrite_margin (a tie keeps
    the submitted one). A submitted hypothesis that no longer exists (its
    cell's scene changed) scores 0 and is no longer confirmed;
  - on FINISHING, a task with no submission gets its best candidate if it
    reaches finishing_min_score.
With provisional submissions off, provisional candidates are used only on
FINISHING.

Survivor tasks are told apart by the one QR code (booklet v6.4): a task with
qr 'with' is the survivor in the code's cell, one with qr 'without' any
other survivor. The code's cell is where its decodes were placed (margin
rule, spec 8.1). A code near a doorway read from the neighbouring cell can
be pushed across the boundary by that rule, so if the code's cell is not a
scene cell with survivor votes, a side neighbour that is one is taken when
most of the code's placed points there lie within qr_link_band_m of their
shared boundary.
The QR task's message is the most decoded text linked to a survivor this
way; unlinked texts are used only when finishing, and stray texts never.
"""

from collections import Counter
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from lite3_perception.core.cell_map import CellMap, NONE_SCENE
from lite3_perception.core.competition import ANY, Competition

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
    confirmed: bool = True

    @property
    def key(self) -> Tuple:
        """Return what the submission says, without score or kind."""
        return (self.scene_type, self.label, self.cell, self.message)

    def pos(self, pitch: float) -> Optional[Tuple[float, float]]:
        """Cell centre in arena, 2 decimals (11.2); None without a cell."""
        if self.cell is None:
            return None
        return (round(self.cell[0] * pitch, 2), round(self.cell[1] * pitch, 2))


class QrTally:
    """
    Decoded QR texts, counted (first decoded wins ties), and where they are.

    Texts in ignore (stray codes in practice arenas) are counted but never
    an answer. place() records a decode placed by lidar; add_code() a
    placed qr_code detection without text.
    """

    def __init__(self, ignore: Sequence[str] = ()) -> None:
        """Start empty."""
        self.counts: Counter = Counter()
        self._order: List[str] = []
        self.ignore = frozenset(ignore)
        self.points: Dict[str, List[Tuple[Cell, Tuple[float, float]]]] = {}
        self.code_cells: Counter = Counter()

    def answers(self) -> List[str]:
        """Texts that may answer the QR task, in first-decoded order."""
        return [t for t in self._order if t not in self.ignore]

    def add(self, text: str) -> None:
        """Count one decode."""
        if text not in self.counts:
            self._order.append(text)
        self.counts[text] += 1

    def place(self, text: str, cell: Cell, point: Tuple[float, float]
              ) -> None:
        """Record where one decode of text was placed (cell, arena xy)."""
        self.points.setdefault(text, []).append(
            (tuple(cell), (float(point[0]), float(point[1]))))

    def add_code(self, cell: Cell) -> None:
        """Count one placed qr_code detection (a code, text unknown)."""
        self.code_cells[tuple(cell)] += 1

    def cell_of(self, text: str) -> Optional[Cell]:
        """Cell holding most placed decodes of text (first placed on ties)."""
        placed = self.points.get(text)
        if not placed:
            return None
        cells = Counter(c for c, _ in placed)
        first = [c for c, _ in placed]
        return max(cells, key=lambda c: (cells[c], -first.index(c)))

    def rank(self, text: str) -> Tuple[int, int]:
        """Sort key: more decodes first, then first decoded."""
        return (self.counts[text], -self._order.index(text))

    def best(self) -> Optional[Tuple[str, int]]:
        """(text, count) of the most decoded answer text, or None."""
        texts = self.answers()
        if not texts:
            return None
        text = max(texts, key=self.rank)
        return text, self.counts[text]


class TaskBook:
    """State of every task: candidates and what was submitted."""

    def __init__(self, competition: Competition, item_min_score: float,
                 submit_threshold: float, overwrite_margin: float,
                 finishing_min_score: float,
                 survivor_tasks_distinct_cells: bool = True,
                 provisional: bool = False, cell_pitch_m: float = 1.02,
                 qr_link_band_m: float = 0.15) -> None:
        """Set the rules; tasks come from competition.yaml in YAML order."""
        self.comp = competition
        self.item_min = item_min_score
        self.threshold = submit_threshold
        self.margin = overwrite_margin
        self.finishing_min = finishing_min_score
        self.distinct = survivor_tasks_distinct_cells
        self.provisional = provisional
        self.pitch = cell_pitch_m
        self.band = qr_link_band_m
        self.tasks = {t.task_id: t for t in competition.tasks}
        self.submitted: Dict[str, Candidate] = {}
        self.link: Optional[Tuple[str, Cell]] = None   # as of hypotheses()

    # Hypotheses ----------------------------------------------------------

    def _items(self, cmap: CellMap, task, min_score: float,
               finishing: bool = False) -> List[Candidate]:
        out = []
        labels = (self.comp.vocab.hazard_labels if task.label == ANY
                  else (task.label,))
        for cell in cmap.scene_cells(finishing):
            scene = cmap.scene(cell, finishing)
            if task.scene_type and task.scene_type != scene:
                continue
            for label in labels:
                score = cmap.item_score(cell, label)
                if score >= min_score and score > 0:
                    out.append(Candidate(task.task_id, task.task_type, scene,
                                         label, cell, '', score,
                                         cmap.resolved(cell) == scene))
        return out

    # QR link --------------------------------------------------------------

    @staticmethod
    def _survivor_cell(cmap: CellMap, cell: Cell, scene_cells: set) -> bool:
        """Whether a survivor could be submitted in the cell."""
        return cell in scene_cells and cmap.survivor_score(cell) > 0

    def _neighbour_link(self, cmap: CellMap, qr: QrTally, text: str,
                        cell: Cell, scene_cells: set) -> Optional[Cell]:
        """Side neighbour of cell holding the code's survivor, or None."""
        points = [p for c, p in qr.points[text] if c == cell]
        best = None
        for axis in (0, 1):
            for step in (-1, 1):
                other = list(cell)
                other[axis] += step
                other = tuple(other)
                if not self._survivor_cell(cmap, other, scene_cells):
                    continue
                score = cmap.survivor_score(other)
                boundary = (cell[axis] + step / 2.0) * self.pitch
                near = sum(abs(p[axis] - boundary) <= self.band
                           for p in points)
                if 2 * near > len(points) and (best is None
                                               or score > best[0]):
                    best = (score, other)
        return None if best is None else best[1]

    def find_link(self, cmap: CellMap, qr: QrTally, finishing: bool = False
                  ) -> Optional[Tuple[str, Cell]]:
        """
        (QR text, survivor cell) of the best-decoded linked text.

        Only a scene cell with survivor votes can hold the code's survivor:
        survivor votes that leak into a corridor cell must not take the
        link. A submitted QR text that is still linked is kept unless
        another linked text leads it by overwrite_margin decodes.
        """
        scene_cells = set(cmap.scene_cells(finishing))
        linked: Dict[str, Cell] = {}
        for text in qr.answers():
            cell = qr.cell_of(text)
            if cell is None:
                continue
            if not self._survivor_cell(cmap, cell, scene_cells):
                cell = self._neighbour_link(cmap, qr, text, cell,
                                            scene_cells)
                if cell is None:
                    continue
            linked[text] = cell
        if not linked:
            return None
        best = max(linked, key=qr.rank)
        held = next((s.message for s in self.submitted.values()
                     if s.task_type == 'qr' and s.message in linked), None)
        if held is not None and \
                qr.counts[best] < qr.counts[held] + self.margin:
            best = held
        return best, linked[best]

    # Survivors ------------------------------------------------------------

    def _survivors(self, cmap: CellMap, task, cells: Sequence[Cell],
                   min_score: float, taken: set,
                   finishing: bool = False) -> List[Candidate]:
        out = []
        scene_cells = set(cmap.scene_cells(finishing))
        for cell in cells:
            if cell not in scene_cells or (self.distinct and cell in taken):
                continue
            scene = cmap.scene(cell, finishing)
            if task.scene_type != ANY and scene != task.scene_type:
                continue
            score = cmap.survivor_score(cell)
            if score >= min_score and score > 0:
                out.append(Candidate(task.task_id, task.task_type, scene, '',
                                     cell, '', score,
                                     cmap.resolved(cell) == scene))
        return out

    def _unlinked_guess(self, cmap: CellMap, qr: QrTally, min_score: float,
                        finishing: bool) -> List[Cell]:
        """
        Cells for a 'with' task when finishing with no QR link.

        The survivor cell with the most code evidence (placed qr_code
        detections, then VLM qr_visible votes); with none, every survivor
        cell but the strongest, which is left for the 'without' task.
        """
        cells = [c for c in cmap.scene_cells(finishing)
                 if cmap.survivor_score(c) >= min_score
                 and cmap.survivor_score(c) > 0]
        evidence = {c: (qr.code_cells[c], cmap.qr_score(c)) for c in cells}
        if any(e > (0, 0) for e in evidence.values()):
            return [max(cells, key=lambda c: (evidence[c],
                                              cmap.survivor_score(c)))]
        if len(cells) < 2:
            return []
        strongest = max(cells, key=lambda c: (cmap.survivor_score(c),
                                              (-c[0], -c[1])))
        return [c for c in cells if c != strongest]

    def _survivor_hyps(self, cmap: CellMap, qr: QrTally, min_score: float,
                       finishing: bool, final: bool
                       ) -> Dict[str, List[Candidate]]:
        linked = self.link[1] if self.link else None
        out: Dict[str, List[Candidate]] = {}
        taken: set = set()
        tasks = [t for t in self.comp.tasks if t.task_type == 'survivor']
        # 'with' tasks first: their cell is not available to the others.
        for task in sorted(tasks, key=lambda t: t.qr != 'with'):
            if task.qr == 'with':
                if linked is not None:
                    cells = [linked]
                elif final:
                    cells = self._unlinked_guess(cmap, qr, min_score,
                                                 finishing)
                else:
                    cells = []
            else:
                cells = [c for c in cmap.scene_cells(finishing)
                         if c != linked]
            hyps = self._order(self._survivors(cmap, task, cells, min_score,
                                               taken, finishing))
            out[task.task_id] = hyps
            if hyps:
                taken.add(hyps[0].cell)
        return out

    def hypotheses(self, cmap: CellMap, qr: QrTally, min_score: float,
                   finishing: bool = False) -> Dict[str, List[Candidate]]:
        """
        Every hypothesis per task at or above min_score, best first.

        Confirmed hypotheses come before provisional ones, which are
        included with provisional submissions on or when finishing.
        """
        final = finishing
        finishing = finishing or self.provisional
        self.link = self.find_link(cmap, qr, finishing)
        survivors = self._survivor_hyps(cmap, qr, min_score, finishing,
                                        final)
        out: Dict[str, List[Candidate]] = {}
        for task in self.comp.tasks:
            kind = task.task_type
            if kind in ('object', 'hazard'):
                hyps = self._order(self._items(cmap, task, min_score,
                                               finishing))
            elif kind == 'survivor':
                hyps = survivors[task.task_id]
            elif kind == 'qr':
                if self.link is not None:
                    best = (self.link[0], qr.counts[self.link[0]])
                else:
                    best = qr.best() if final else None
                hyps = [] if best is None or best[1] < min_score else [
                    Candidate(task.task_id, kind, message=best[0],
                              score=float(best[1]))]
            else:
                hyps = []
            out[task.task_id] = hyps
        return out

    def _order(self, hyps: List[Candidate]) -> List[Candidate]:
        """Preferred candidate first, then by score."""
        hyps = sorted(hyps, key=lambda c: (-c.score, not c.confirmed,
                                           c.cell or (0, 0)))
        conf = next((c for c in hyps if c.confirmed), None)
        prov = next((c for c in hyps if not c.confirmed), None)
        if conf is not None and (prov is None
                                 or prov.score < conf.score + self.margin):
            hyps.remove(conf)
            hyps.insert(0, conf)
        return hyps

    def _against_link(self, sub: Candidate) -> bool:
        """Whether the QR link now rules a submitted hypothesis out."""
        if self.link is None:
            return False
        text, cell = self.link
        if sub.task_type == 'qr':
            return sub.message != text
        task = self.tasks.get(sub.task_id)
        if sub.task_type != 'survivor' or task is None:
            return False
        return (sub.cell != cell) if task.qr == 'with' else (sub.cell == cell)

    def _score_now(self, cmap: CellMap, qr: QrTally, sub: Candidate) -> float:
        """Return the support of a submitted hypothesis now; 0 if gone."""
        if self._against_link(sub):
            return 0.0
        if sub.task_type == 'qr':
            return float(qr.counts[sub.message])
        if sub.cell is None or cmap.leading(sub.cell) != sub.scene_type \
                or sub.scene_type == NONE_SCENE:
            return 0.0
        if sub.task_type == 'survivor':
            return cmap.survivor_score(sub.cell)
        return cmap.item_score(sub.cell, sub.label)

    def _confirmed_now(self, cmap: CellMap, sub: Candidate) -> bool:
        """Whether a submitted hypothesis is confirmed by the map now."""
        if self._against_link(sub):
            return False
        if sub.task_type == 'qr':
            return True
        return sub.cell is not None and sub.scene_type != NONE_SCENE and \
            cmap.resolved(sub.cell) == sub.scene_type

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
                if best.confirmed and not sub.confirmed:
                    self.submitted[task.task_id] = best   # now confirmed
                continue
            if best.confirmed != self._confirmed_now(cmap, sub):
                if best.score >= self.threshold:
                    out.append(best)
            elif best.score >= self._score_now(cmap, qr, sub) + self.margin:
                out.append(best)
        for c in out:
            self.submitted[c.task_id] = c
        return out

    def candidate(self, cmap: CellMap, qr: QrTally, task_id: str
                  ) -> Optional[Candidate]:
        """Return the best hypothesis of a task (for the debug display)."""
        hyps = self.hypotheses(cmap, qr, 0.0).get(task_id, [])
        return hyps[0] if hyps else None
