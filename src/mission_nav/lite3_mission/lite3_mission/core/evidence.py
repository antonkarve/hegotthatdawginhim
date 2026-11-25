"""
One feature of a kind in the course: the one with the most evidence.

The course has one staircase and one curtain (owner, 2026-11-25). Perception
sometimes reports several: run2 had two curtain sides of one cell, run4 three
stairs cells, the false (2, -2) last. Evidence is the sum of the confidences
of a candidate's accepted hints; the kept candidate is replaced only by one
whose evidence has become greater, and never while frozen (the robot is
crossing or pushing through the kept one). With run4's hints this keeps the
real stairs (2, -1), where "newest wins" would have ended on (2, -2).

ROS-free.
"""

from typing import Dict, Generic, Hashable, Optional, Tuple, TypeVar

K = TypeVar('K', bound=Hashable)


class SingleFeature(Generic[K]):
    """Evidence per candidate; keeps the strongest."""

    def __init__(self) -> None:
        self.evidence: Dict[K, float] = {}
        self.kept: Optional[K] = None

    def add(self, key: K, confidence: float, frozen: bool = False
            ) -> Tuple[bool, Optional[K]]:
        """
        Add one accepted hint; return (kept changed, previous kept).

        A first candidate is kept at once. While frozen, evidence still
        accumulates but the kept candidate does not change.
        """
        self.evidence[key] = self.evidence.get(key, 0.0) + confidence
        if self.kept is None:
            self.kept = key
            return True, None
        if key == self.kept or frozen or \
                self.evidence[key] <= self.evidence[self.kept]:
            return False, self.kept
        previous, self.kept = self.kept, key
        return True, previous
