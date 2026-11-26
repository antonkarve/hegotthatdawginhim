"""
Stage 3 state: camera feed, scene queries, QR decodes and topic health.

Pure Python; the ROS bridge feeds it, the UI reads snapshots.
"""

from collections import deque
from dataclasses import dataclass, field, replace
import threading
from typing import Deque, Dict, List, Optional, Sequence, Tuple


@dataclass
class Frame:
    """The newest frame of the selected camera."""

    camera: str
    jpeg: bytes
    stamp_s: float
    received_at: float
    seq: int


class CameraFeed:
    """Holds the selected camera and its newest frame; measures its cost."""

    def __init__(self, window_s: float = 10.0) -> None:
        """Start with no camera selected."""
        self._lock = threading.Lock()
        self._camera: Optional[str] = None
        self._frame: Optional[Frame] = None
        self._seq = 0
        self._window_s = window_s
        self._arrivals: Deque[Tuple[float, int]] = deque()

    def select(self, camera: Optional[str]) -> None:
        """Choose a camera, or None for off; the old frame is dropped."""
        with self._lock:
            if camera != self._camera:
                self._camera = camera
                self._frame = None
                self._arrivals.clear()

    @property
    def camera(self) -> Optional[str]:
        """Return the selected camera, or None."""
        with self._lock:
            return self._camera

    def on_frame(self, camera: str, jpeg: bytes, stamp_s: float, now: float) -> None:
        """Store a frame if it is from the selected camera."""
        with self._lock:
            if camera != self._camera:
                return
            self._seq += 1
            self._frame = Frame(camera, bytes(jpeg), stamp_s, now, self._seq)
            self._arrivals.append((now, len(jpeg)))
            self._trim(now)

    def _trim(self, now: float) -> None:
        while self._arrivals and self._arrivals[0][0] < now - self._window_s:
            self._arrivals.popleft()

    def latest(self) -> Optional[Frame]:
        """Return the newest frame, or None."""
        with self._lock:
            return self._frame

    def rate(self, now: float) -> Tuple[float, float]:
        """Return frames per second and kilobytes per second over the window."""
        with self._lock:
            self._trim(now)
            n = len(self._arrivals)
            total = sum(b for _, b in self._arrivals)
        return n / self._window_s, total / 1024.0 / self._window_s


@dataclass
class SceneQuery:
    """One scene request (a cell view) and the answers to it."""

    request_id: int
    cell: Tuple[int, int]
    cameras: List[str]
    jpeg: bytes
    received_at: float
    results: List[dict] = field(default_factory=list)


@dataclass
class QrRead:
    """One decoded QR text."""

    received_at: float
    camera: str
    text: str
    stray: bool


class ScenesAndQr:
    """The last scene queries with their results, and the QR decode log."""

    def __init__(self, keep_queries: int = 10, keep_qr: int = 200,
                 stray_qr: Sequence[str] = ()) -> None:
        """Create empty logs; stray_qr texts are flagged as not mission codes."""
        self._lock = threading.Lock()
        self._queries: Dict[int, SceneQuery] = {}
        self._order: Deque[int] = deque()
        self._keep = keep_queries
        self._orphans: Dict[int, List[dict]] = {}
        self._qr: Deque[QrRead] = deque(maxlen=keep_qr)
        self._stray = {s.strip() for s in stray_qr}

    def on_request(self, request_id: int, cell: Tuple[int, int], cameras: Sequence[str],
                   jpeg: bytes, now: float) -> None:
        """Store a scene request; answers that came first are attached."""
        with self._lock:
            q = SceneQuery(request_id, cell, list(cameras), bytes(jpeg), now,
                           self._orphans.pop(request_id, []))
            if request_id not in self._queries:
                self._order.append(request_id)
            self._queries[request_id] = q
            while len(self._order) > self._keep:
                self._queries.pop(self._order.popleft(), None)

    def on_result(self, request_id: int, result: dict) -> None:
        """Attach one backend's answer to its request."""
        with self._lock:
            q = self._queries.get(request_id)
            if q is not None:
                q.results.append(result)
            else:
                lst = self._orphans.setdefault(request_id, [])
                lst.append(result)
                # Bound the orphans: answers to requests never seen (the
                # dashboard started late) are kept only briefly.
                while len(self._orphans) > 50:
                    self._orphans.pop(next(iter(self._orphans)))

    def on_qr(self, camera: str, text: str, now: float) -> None:
        """Log a decoded QR text."""
        with self._lock:
            self._qr.append(QrRead(now, camera, text, text.strip() in self._stray))

    def clear(self) -> None:
        """Forget every query and QR decode (a reset: a new run)."""
        with self._lock:
            self._queries.clear()
            self._order.clear()
            self._orphans.clear()
            self._qr.clear()

    def queries(self) -> List[SceneQuery]:
        """Return the stored queries, newest first."""
        with self._lock:
            return [replace(self._queries[r], results=list(self._queries[r].results))
                    for r in reversed(self._order) if r in self._queries]

    def qr_log(self) -> List[QrRead]:
        """Return the QR decodes, newest first."""
        with self._lock:
            return list(reversed(self._qr))


@dataclass
class TopicRow:
    """One line of the Health tab."""

    topic: str
    count: int
    rate_hz: float
    age_s: Optional[float]
    kb_s: Optional[float]


class TopicStats:
    """Message counts, rates, ages and (where known) bytes per topic."""

    def __init__(self, window_s: float = 10.0) -> None:
        """Create empty statistics with a sliding window for rates."""
        self._lock = threading.Lock()
        self._window_s = window_s
        self._count: Dict[str, int] = {}
        self._last: Dict[str, float] = {}
        self._arrivals: Dict[str, Deque[Tuple[float, int]]] = {}
        self._sized: set = set()

    def on_message(self, topic: str, now: float, size: Optional[int] = None) -> None:
        """Count one message; size in bytes if known."""
        with self._lock:
            self._count[topic] = self._count.get(topic, 0) + 1
            self._last[topic] = now
            dq = self._arrivals.setdefault(topic, deque())
            dq.append((now, size or 0))
            if size is not None:
                self._sized.add(topic)
            while dq and dq[0][0] < now - self._window_s:
                dq.popleft()

    def register(self, topic: str) -> None:
        """List a topic before its first message."""
        with self._lock:
            self._count.setdefault(topic, 0)

    def rows(self, now: float) -> List[TopicRow]:
        """Return one row per topic, sorted by name."""
        out = []
        with self._lock:
            for topic in sorted(self._count):
                dq = self._arrivals.get(topic, deque())
                recent = [(t, b) for t, b in dq if t >= now - self._window_s]
                last = self._last.get(topic)
                kb = (sum(b for _, b in recent) / 1024.0 / self._window_s
                      if topic in self._sized else None)
                out.append(TopicRow(topic, self._count[topic],
                                    len(recent) / self._window_s,
                                    None if last is None else now - last, kb))
        return out

    def total_kb_s(self, now: float) -> float:
        """Return the received kilobytes per second over all sized topics."""
        return sum(r.kb_s or 0.0 for r in self.rows(now))


@dataclass
class Sighting:
    """One survivor detection located by perception (/perception/located)."""

    received_at: float
    camera: str
    class_name: str
    score: float
    cell: Optional[Tuple[int, int]]
    xy: Optional[Tuple[float, float]]
    range_m: float
    valid: bool
    reason: str

    @property
    def source(self) -> str:
        """Return 'detector' or 'vlm box' (scene boxes from the VLM)."""
        return 'vlm box' if self.class_name.startswith('vlm:') else 'detector'


@dataclass
class SurvivorCell:
    """Everything seen about survivors in one cell."""

    cell: Tuple[int, int]
    detector_valid: int = 0
    detector_rejected: int = 0
    vlm_boxes: int = 0
    best_score: float = 0.0
    scene_yes: int = 0
    scene_no: int = 0
    last_seen: float = 0.0
    last_reject: str = ''


class SurvivorLog:
    """
    Survivor evidence: detector and VLM-box sightings, and VLM scene answers.

    A located detection counts if its class name contains one of the
    configured markers ('survivor' for the detector, 'printed_person' for the
    VLM scene boxes). Scene answers count per cell from printed_person_visible.
    """

    def __init__(self, markers: Sequence[str] = ('survivor', 'printed_person'),
                 keep: int = 300) -> None:
        """Create an empty log keeping the newest keep sightings."""
        self._lock = threading.Lock()
        self._markers = tuple(m for m in markers if m)
        self._log: Deque[Sighting] = deque(maxlen=keep)
        self._cells: Dict[Tuple[int, int], SurvivorCell] = {}

    def clear(self) -> None:
        """Forget every sighting and cell (a new run: the cells changed frame)."""
        with self._lock:
            self._log.clear()
            self._cells.clear()

    def is_survivor(self, class_name: str) -> bool:
        """Return True for a survivor class."""
        return any(m in class_name for m in self._markers)

    def _cell(self, cell: Tuple[int, int]) -> SurvivorCell:
        c = self._cells.get(cell)
        if c is None:
            c = self._cells[cell] = SurvivorCell(cell)
        return c

    def on_detection(self, s: Sighting) -> bool:
        """Record a located detection; return False if it is not a survivor."""
        if not self.is_survivor(s.class_name):
            return False
        with self._lock:
            self._log.append(s)
            if s.cell is None:
                return True
            c = self._cell(s.cell)
            c.last_seen = max(c.last_seen, s.received_at)
            if s.source == 'vlm box':
                c.vlm_boxes += 1
            elif s.valid:
                c.detector_valid += 1
                c.best_score = max(c.best_score, s.score)
            else:
                c.detector_rejected += 1
                c.last_reject = s.reason
        return True

    def on_scene(self, cell: Tuple[int, int], success: bool, person: bool,
                 now: float) -> None:
        """Record a VLM scene answer's printed_person_visible for a cell."""
        if not success:
            return
        with self._lock:
            c = self._cell(cell)
            if person:
                c.scene_yes += 1
                c.last_seen = max(c.last_seen, now)
            else:
                c.scene_no += 1

    def cells(self) -> List[SurvivorCell]:
        """Return cells with any survivor evidence, strongest first."""
        with self._lock:
            rows = [replace(c) for c in self._cells.values()
                    if c.detector_valid or c.detector_rejected or c.vlm_boxes
                    or c.scene_yes]

        def strength(c: SurvivorCell) -> int:
            return c.detector_valid + c.vlm_boxes + c.scene_yes
        return sorted(rows, key=lambda c: (-strength(c), c.cell))

    def recent(self) -> List[Sighting]:
        """Return the sightings, newest first."""
        with self._lock:
            return list(reversed(self._log))
