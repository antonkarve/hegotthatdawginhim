"""
Score VLM hazard answers on annotated sample frames (P4, hazard signs).

ROS-free. Each sample lists the hazard signs that must be named (clearly
identifiable in the view) and those that may be named (partly visible, cut
off or too blurred to require). A label in neither set is a false alarm,
which is what costs points: a wrong hazard vote can put M02 in the wrong
cell.
"""

from collections import defaultdict
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Sequence, Tuple


@dataclass(frozen=True)
class Sample:
    """One annotated view."""

    sample_id: str
    t: float
    camera: str
    required: Tuple[str, ...]
    optional: Tuple[str, ...] = ()
    condition: str = 'clear'
    note: str = ''


@dataclass(frozen=True)
class Score:
    """One answer against its sample."""

    found: Tuple[str, ...]          # required labels named
    missed: Tuple[str, ...]         # required labels not named
    false: Tuple[str, ...]          # labels in neither set

    @property
    def exact(self) -> bool:
        """All required named and no false alarm."""
        return not self.missed and not self.false


@dataclass
class ConditionTotals:
    """Sums over the answers of one condition."""

    answers: int = 0
    required: int = 0
    found: int = 0
    false: int = 0
    exact: int = 0
    false_labels: Dict[str, int] = field(default_factory=dict)


def parse_samples(data: Iterable[dict], vocab: Sequence[str]) -> List[Sample]:
    """Build samples from YAML rows; reject labels outside vocab."""
    out = []
    for n, row in enumerate(data):
        required = tuple(row.get('required') or ())
        optional = tuple(row.get('optional') or ())
        for label in required + optional:
            if label not in vocab:
                raise ValueError(f'sample {n}: unknown hazard {label!r}')
        out.append(Sample(str(row['id']), float(row['t']), str(row['camera']),
                          required, optional,
                          str(row.get('condition', 'clear')),
                          str(row.get('note', ''))))
    return out


def score(sample: Sample, labels: Iterable[str]) -> Score:
    """Compare one answer's hazard labels with the sample."""
    got = set(labels)
    allowed = set(sample.required) | set(sample.optional)
    return Score(tuple(sorted(got & set(sample.required))),
                 tuple(sorted(set(sample.required) - got)),
                 tuple(sorted(got - allowed)))


def totals(results: Iterable[Tuple[Sample, Score]]
           ) -> Dict[str, ConditionTotals]:
    """Per-condition sums, plus 'all'."""
    out: Dict[str, ConditionTotals] = defaultdict(ConditionTotals)
    for sample, s in results:
        for key in (sample.condition, 'all'):
            t = out[key]
            t.answers += 1
            t.required += len(sample.required)
            t.found += len(s.found)
            t.false += len(s.false)
            t.exact += int(s.exact)
            for label in s.false:
                t.false_labels[label] = t.false_labels.get(label, 0) + 1
    return dict(out)
