"""
A tree of static transforms, for tools that read /tf_static from a bag.

ROS-free. Each frame has at most one parent, as in tf2; lookups walk up to
the common ancestor.
"""

from typing import Dict, List, Optional, Tuple

import numpy as np

from lite3_perception.core.projection import invert


class StaticTree:
    """Parent -> child transforms, child frame pose in parent coordinates."""

    def __init__(self) -> None:
        """Start empty."""
        self._parent: Dict[str, Tuple[str, np.ndarray]] = {}

    def add(self, parent: str, child: str, t_parent_child: np.ndarray) -> None:
        """Add or replace the transform of child in parent."""
        self._parent[child] = (parent, np.asarray(t_parent_child, dtype=float))

    def copy(self) -> 'StaticTree':
        """Return an independent copy."""
        other = StaticTree()
        other._parent = dict(self._parent)
        return other

    def frames(self) -> List[str]:
        """Return every frame named in the tree."""
        names = set(self._parent)
        names.update(p for p, _ in self._parent.values())
        return sorted(names)

    def _to_root(self, frame: str) -> List[Tuple[str, np.ndarray]]:
        """(frame, pose of frame in root) for frame and each ancestor."""
        chain = [(frame, np.eye(4))]
        seen = {frame}
        while chain[-1][0] in self._parent:
            parent, t = self._parent[chain[-1][0]]
            if parent in seen:
                raise ValueError(f'TF loop at {parent}')
            seen.add(parent)
            chain = [(f, t @ m) for f, m in chain] + [(parent, np.eye(4))]
        return chain

    def lookup(self, target: str, source: str) -> Optional[np.ndarray]:
        """
        Return the pose of source in target (maps source points to target).

        None if the frames are not connected.
        """
        up_source = dict(self._to_root(source))
        up_target = dict(self._to_root(target))
        common = [f for f in up_source if f in up_target]
        if not common:
            return None
        # Both dicts express poses in their own root; the roots match when
        # a common frame exists.
        return invert(up_target[target]) @ up_source[source]
