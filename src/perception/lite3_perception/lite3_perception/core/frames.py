"""
Frame buffers matched by image stamp (spec 6.3; extended in P4 and P6).

ROS-free and thread-safe. A StampBuffer keeps items per camera for a time
window, measured in image stamps (so bag replay and live behave the same),
and finds them by stamp, never by arrival order: detections can arrive
hundreds of milliseconds after their frame.
"""

import threading
from collections import deque
from typing import Any, Deque, Dict, Optional, Tuple

STAMP_TOLERANCE_S = 1e-4


class StampBuffer:
    """Items per camera, kept for window_s of image time."""

    def __init__(self, window_s: float) -> None:
        """Create empty buffers."""
        self._window = window_s
        self._items: Dict[str, Deque[Tuple[float, Any]]] = {}
        self._lock = threading.Lock()

    def put(self, camera: str, stamp: float, item: Any) -> None:
        """Add an item; drop the camera's items older than the window."""
        with self._lock:
            q = self._items.setdefault(camera, deque())
            if q and stamp < q[-1][0]:
                q.clear()                    # stamps went back: bag loop
            q.append((stamp, item))
            while q and q[0][0] < stamp - self._window:
                q.popleft()

    def get(self, camera: str, stamp: float) -> Optional[Any]:
        """The item with this stamp, or None if it is not (or no longer) kept."""
        with self._lock:
            for s, item in reversed(self._items.get(camera, ())):
                if abs(s - stamp) <= STAMP_TOLERANCE_S:
                    return item
                if s < stamp - STAMP_TOLERANCE_S:
                    break
        return None

    def __len__(self) -> int:
        """Total items kept, over all cameras."""
        with self._lock:
            return sum(len(q) for q in self._items.values())
