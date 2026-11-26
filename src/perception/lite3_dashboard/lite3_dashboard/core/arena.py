"""
Arena map state for the map view and the cell panel: geometry and storage.

All positions are in the arena frame (docs/SPEC.md 6) unless a frame is named.
Pure Python plus numpy; the ROS bridge converts messages into these types.
"""

from collections import deque
from dataclasses import dataclass, field, replace
import math
import threading
from typing import Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

Pose2 = Tuple[float, float, float]          # x, y, yaw
Cell = Tuple[int, int]

# lite3_interfaces/Hint kinds and AttentionRequest types (docs/SPEC.md 7.2).
HINT_KINDS = {0: 'unknown', 1: 'curtain', 2: 'stairs', 3: 'terrain', 4: 'slots',
              5: 'final_tape'}
ATTENTION_TYPES = {0: 'unknown', 1: 'APPROACH', 2: 'SECOND_VIEW'}
# visualization_msgs/Marker types and actions used here.
M_CUBE, M_SPHERE, M_CYLINDER = 1, 2, 3
M_LINE_STRIP, M_LINE_LIST, M_CUBE_LIST, M_SPHERE_LIST, M_POINTS = 4, 5, 6, 7, 8
M_TEXT = 9
A_ADD, A_DELETE, A_DELETEALL = 0, 2, 3


# ----- geometry

def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    """Return the yaw of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def compose(a: Pose2, b: Pose2) -> Pose2:
    """Return a * b: pose b, given in frame a, expressed in a's parent frame."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by,
            math.atan2(math.sin(at + bt), math.cos(at + bt)))


def apply(pose: Pose2, x: float, y: float) -> Tuple[float, float]:
    """Return point (x, y), given in the pose's frame, in the parent frame."""
    px, py, t = pose
    c, s = math.cos(t), math.sin(t)
    return (px + c * x - s * y, py + s * x + c * y)


def cell_of(x: float, y: float, pitch: float) -> Cell:
    """Return the cell containing a point (docs/SPEC.md 6.2)."""
    return (int(round(x / pitch)), int(round(y / pitch)))


def cell_centre(cell: Cell, pitch: float) -> Tuple[float, float]:
    """Return the centre of a cell."""
    return (cell[0] * pitch, cell[1] * pitch)


def side_segment(a: Cell, b: Cell, pitch: float) -> Optional[Tuple[float, float, float, float]]:
    """Return the shared edge of two 4-neighbour cells as x1, y1, x2, y2."""
    di, dj = b[0] - a[0], b[1] - a[1]
    if abs(di) + abs(dj) != 1:
        return None
    mx, my = (a[0] + b[0]) * pitch / 2.0, (a[1] + b[1]) * pitch / 2.0
    h = pitch / 2.0
    if di:
        return (mx, my - h, mx, my + h)
    return (mx - h, my, mx + h, my)


def load_pitch(path: Optional[str], default: float = 1.02) -> float:
    """Read cell_pitch_m from the shared arena.yaml; the default if unreadable."""
    if not path:
        return default
    try:
        import yaml
        with open(path, encoding='utf-8') as f:
            return float(yaml.safe_load(f)['cell_pitch_m'])
    except (OSError, KeyError, TypeError, ValueError):
        return default


def grid_to_gray(data: Sequence[int], width: int, height: int) -> np.ndarray:
    """
    Return an OccupancyGrid as a height x width uint8 image, row 0 at the origin.

    Unknown is mid grey, free white, occupied black, with shades in between.
    """
    a = np.asarray(data, dtype=np.int16).reshape(height, width)
    img = np.full(a.shape, 200, dtype=np.uint8)
    known = (a >= 0) & (a <= 100)
    img[known] = (255 - (a[known].astype(np.int32) * 255) // 100).astype(np.uint8)
    return img


# ----- stored items

@dataclass
class MapGrid:
    """An occupancy grid and where it lies in its frame."""

    frame: str
    width: int
    height: int
    resolution: float
    origin: Pose2
    image: np.ndarray
    version: int = 0


@dataclass
class HintInfo:
    """Latest hint per hint_id."""

    hint_id: int
    kind: int
    near: Cell
    far: Cell
    position: Tuple[float, float]
    confidence: float
    received_at: float
    first_at: float = 0.0
    count: int = 1

    @property
    def kind_name(self) -> str:
        """Return the kind as a word."""
        return HINT_KINDS.get(self.kind, str(self.kind))


@dataclass
class AttentionInfo:
    """An open attention request."""

    request_id: int
    type: int
    priority: int
    target: Optional[Cell]
    point: Optional[Tuple[float, float]]
    reason: str
    received_at: float
    expires_at: float

    @property
    def type_name(self) -> str:
        """Return the type as a word."""
        return ATTENTION_TYPES.get(self.type, str(self.type))


@dataclass
class Marker2D:
    """A marker flattened to the plane, in its own frame."""

    frame: str
    ns: str
    id: int
    type: int
    pose: Pose2
    scale: Tuple[float, float]
    color: Tuple[float, float, float, float]
    points: List[Tuple[float, float]] = field(default_factory=list)
    colors: List[Tuple[float, float, float, float]] = field(default_factory=list)
    text: str = ''


def attention_expiry(received_at: float, stamp_s: float, expires_s: float,
                     default_lifetime_s: float = 60.0) -> float:
    """
    Return the local time an attention request expires.

    Uses its lifetime (expires minus stamp, both on the robot's clock), so the
    laptop's clock offset does not matter.
    """
    life = expires_s - stamp_s
    if not (0.0 < life < 3600.0):
        life = default_lifetime_s
    return received_at + life


def hint_shape(h: HintInfo, pitch: float):
    """
    Return how to draw a hint.

    ('edge', x1, y1, x2, y2) for a curtain on the near/far boundary,
    ('cell', cx, cy) for stairs, terrain, slots,
    ('tape', x, y, x1, y1, x2, y2) for the final tape at its measured midpoint,
    drawn along the near/far boundary direction, or ('point', x, y).
    """
    if h.kind == 1:
        seg = side_segment(h.near, h.far, pitch)
        if seg:
            return ('edge',) + seg
    if h.kind in (2, 3, 4):
        return ('cell',) + cell_centre(h.near, pitch)
    if h.kind == 5:
        seg = side_segment(h.near, h.far, pitch)
        x, y = h.position
        if seg:
            dx, dy = (seg[2] - seg[0]) / 2.0, (seg[3] - seg[1]) / 2.0
            return ('tape', x, y, x - dx, y - dy, x + dx, y + dy)
    return ('point',) + tuple(h.position)


# ----- the state

@dataclass
class ArenaSnapshot:
    """A consistent copy for one UI refresh."""

    pitch: float = 1.02
    map: Optional[MapGrid] = None
    frames: Dict[str, Pose2] = field(default_factory=dict)
    robot: Optional[Pose2] = None
    robot_at: float = 0.0
    robot_frame: str = ''
    trail: List[Tuple[float, float]] = field(default_factory=list)
    hints: List[HintInfo] = field(default_factory=list)
    attention: List[AttentionInfo] = field(default_factory=list)
    stairs_cells: List[Cell] = field(default_factory=list)
    terrain_cells: List[Cell] = field(default_factory=list)
    curtain_sides: List[Tuple[Cell, Cell]] = field(default_factory=list)
    final_boundary: Optional[Tuple[Cell, Cell, float, float]] = None
    lidar_covered: Optional[bool] = None
    cell_texts: Dict[Cell, str] = field(default_factory=dict)
    markers: List[Marker2D] = field(default_factory=list)
    path: List[Tuple[float, float]] = field(default_factory=list)
    path_frame: str = ''


def _cells(flat: Sequence[int]) -> List[Cell]:
    return [(int(flat[i]), int(flat[i + 1])) for i in range(0, len(flat) - 1, 2)]


class ArenaState:
    """Everything the map view draws, fed from the ROS thread."""

    def __init__(self, pitch: float = 1.02, trail_max: int = 600,
                 trail_min_step_m: float = 0.05, per_cell_max: int = 20) -> None:
        """Create an empty state."""
        self._lock = threading.Lock()
        self._pitch = pitch
        self._map: Optional[MapGrid] = None
        self._map_version = 0
        self._frames: Dict[str, Pose2] = {}
        self._robot: Optional[Pose2] = None
        self._robot_at = 0.0
        self._robot_frame = ''
        self._trail: Deque[Tuple[float, float]] = deque(maxlen=trail_max)
        self._trail_step = trail_min_step_m
        self._hints: Dict[int, HintInfo] = {}
        self._attention: Dict[int, AttentionInfo] = {}
        self._stairs: List[Cell] = []
        self._terrain: List[Cell] = []
        self._curtains: List[Tuple[Cell, Cell]] = []
        self._final: Optional[Tuple[Cell, Cell, float, float]] = None
        self._covered: Optional[bool] = None
        self._cell_texts: Dict[Cell, str] = {}
        self._markers: Dict[Tuple[str, int], Marker2D] = {}
        self._path: List[Tuple[float, float]] = []
        self._path_frame = ''
        self._per_cell_max = per_cell_max
        self._results: Dict[Cell, Deque[dict]] = {}
        self._located: Dict[Cell, Deque[dict]] = {}
        self._map_from_arena: Optional[Pose2] = None

    @property
    def pitch(self) -> float:
        """Return the cell pitch."""
        return self._pitch

    # writers

    def set_map(self, frame: str, width: int, height: int, resolution: float,
                origin: Pose2, data: Sequence[int]) -> None:
        """Store a new occupancy grid."""
        img = grid_to_gray(data, width, height)
        with self._lock:
            self._map_version += 1
            self._map = MapGrid(frame, width, height, resolution, origin, img,
                                self._map_version)

    def on_arena_frame(self, map_from_arena: Pose2, tol_m: float = 0.05,
                       tol_rad: float = math.radians(2.0)) -> bool:
        """
        Note map -> arena; a new one clears what belonged to the last run.

        Every bring-up takes the arena frame afresh at the start pose. The
        robot pose, trail, hints, results and markers of an earlier bring-up
        (elsewhere, or before a restart) are in that run's arena frame and
        would be drawn as if they belonged to this one (run6, 2026-11-26:
        pose data at the start left from a stack brought up at another
        spot). Returns True if the state was cleared.
        """
        with self._lock:
            old = self._map_from_arena
            self._map_from_arena = map_from_arena
            if old is None:
                return False
            dyaw = math.remainder(map_from_arena[2] - old[2], 2 * math.pi)
            if math.hypot(map_from_arena[0] - old[0],
                          map_from_arena[1] - old[1]) <= tol_m and \
                    abs(dyaw) <= tol_rad:
                return False
            self._clear_locked()
            return True

    def clear_run(self) -> None:
        """
        Forget everything drawn for the last run (the operator's reset).

        A reset where the robot already stood gives an arena frame within
        on_arena_frame's tolerance, which would keep the old drawing.
        """
        with self._lock:
            self._clear_locked()

    def _clear_locked(self) -> None:
        self._map = None
        self._map_version += 1
        self._frames.clear()
        self._robot, self._robot_at, self._robot_frame = None, 0.0, ''
        self._trail.clear()
        self._hints.clear()
        self._attention.clear()
        self._stairs, self._terrain, self._curtains = [], [], []
        self._final = None
        self._covered = None
        self._cell_texts.clear()
        self._markers.clear()
        self._path, self._path_frame = [], ''
        self._results.clear()
        self._located.clear()

    def set_frame(self, frame: str, pose: Pose2) -> None:
        """Store where a frame lies in the arena frame."""
        with self._lock:
            self._frames[frame] = pose

    def set_robot(self, pose: Pose2, now: float, frame: str = '') -> None:
        """Store the robot pose (of frame); extend the trail after a minimum step."""
        with self._lock:
            self._robot, self._robot_at, self._robot_frame = pose, now, frame
            if not self._trail or math.hypot(
                    pose[0] - self._trail[-1][0],
                    pose[1] - self._trail[-1][1]) >= self._trail_step:
                self._trail.append((pose[0], pose[1]))

    def on_hint(self, h: HintInfo) -> None:
        """Store a hint, keeping its first-seen time and a count."""
        with self._lock:
            old = self._hints.get(h.hint_id)
            h = replace(h, first_at=old.first_at if old else h.received_at,
                        count=(old.count + 1) if old else 1)
            self._hints[h.hint_id] = h

    def on_attention(self, a: AttentionInfo, cancel: bool) -> None:
        """Store or withdraw an attention request."""
        with self._lock:
            if cancel:
                self._attention.pop(a.request_id, None)
            else:
                self._attention[a.request_id] = a

    def set_stairs_cells(self, flat: Sequence[int]) -> None:
        """Store /mission_nav/stairs_cells ([i0, j0, i1, j1, ...])."""
        with self._lock:
            self._stairs = _cells(flat)

    def set_terrain_cells(self, flat: Sequence[int]) -> None:
        """Store /mission_nav/terrain_cells ([i0, j0, ...])."""
        with self._lock:
            self._terrain = _cells(flat)

    def set_curtain_sides(self, flat: Sequence[int]) -> None:
        """Store /mission_nav/curtain_sides ([ai, aj, bi, bj, ...])."""
        cells = _cells(flat)
        with self._lock:
            self._curtains = [(cells[i], cells[i + 1]) for i in range(0, len(cells) - 1, 2)]

    def set_final_boundary(self, values: Sequence[float]) -> None:
        """Store /mission_nav/final_boundary ([near i, near j, far i, far j, x, y])."""
        with self._lock:
            if len(values) >= 6:
                v = [float(x) for x in values[:6]]
                self._final = ((int(v[0]), int(v[1])), (int(v[2]), int(v[3])), v[4], v[5])
            else:
                self._final = None

    def set_lidar_covered(self, covered: bool) -> None:
        """Store /mission_nav/lidar_covered."""
        with self._lock:
            self._covered = bool(covered)

    def on_markers(self, markers: Sequence[Marker2D], actions: Sequence[int],
                   cell_texts: bool = False) -> None:
        """
        Apply a MarkerArray (markers with their actions, in order).

        cell_texts: the array is perception's cell map; its text markers
        replace the per-cell labels instead of being drawn as markers.
        """
        with self._lock:
            if cell_texts:
                for m, act in zip(markers, actions):
                    if act == A_DELETEALL:
                        self._cell_texts = {}
                    elif act == A_ADD and m.type == M_TEXT:
                        self._cell_texts[cell_of(m.pose[0], m.pose[1], self._pitch)] = m.text
                return
            for m, act in zip(markers, actions):
                if act == A_DELETEALL:
                    self._markers = {}
                elif act == A_DELETE:
                    self._markers.pop((m.ns, m.id), None)
                else:
                    self._markers[(m.ns, m.id)] = m

    def set_path(self, frame: str, points: Sequence[Tuple[float, float]]) -> None:
        """Store the Nav2 plan."""
        with self._lock:
            self._path_frame, self._path = frame, list(points)

    def on_scene_result(self, cell: Cell, result: dict) -> None:
        """Keep the latest scene results per cell."""
        with self._lock:
            self._results.setdefault(cell, deque(maxlen=self._per_cell_max)).append(result)

    def on_located(self, cell: Cell, det: dict) -> None:
        """Keep the latest located detections per cell."""
        with self._lock:
            self._located.setdefault(cell, deque(maxlen=self._per_cell_max)).append(det)

    def expire(self, now: float) -> None:
        """Drop attention requests past their expiry."""
        with self._lock:
            for rid in [k for k, a in self._attention.items() if a.expires_at < now]:
                del self._attention[rid]

    # readers

    def frames_wanted(self) -> List[str]:
        """Return the frames the markers and path are in (for TF lookups)."""
        with self._lock:
            frames = {m.frame for m in self._markers.values()}
            if self._map:
                frames.add(self._map.frame)
            if self._path_frame:
                frames.add(self._path_frame)
            return sorted(f for f in frames if f)

    def snapshot(self) -> ArenaSnapshot:
        """Return a consistent copy for the UI."""
        with self._lock:
            return ArenaSnapshot(
                pitch=self._pitch, map=self._map, frames=dict(self._frames),
                robot=self._robot, robot_at=self._robot_at,
                robot_frame=self._robot_frame, trail=list(self._trail),
                hints=[replace(h) for _, h in sorted(self._hints.items())],
                attention=[replace(a) for _, a in sorted(self._attention.items())],
                stairs_cells=list(self._stairs), terrain_cells=list(self._terrain),
                curtain_sides=list(self._curtains), final_boundary=self._final,
                lidar_covered=self._covered, cell_texts=dict(self._cell_texts),
                markers=list(self._markers.values()), path=list(self._path),
                path_frame=self._path_frame)

    def cell_detail(self, cell: Cell, tasks=(), now: float = 0.0) -> List[str]:
        """Return everything known about a cell, as lines for the cell panel."""
        snap = self.snapshot()
        with self._lock:
            results = list(self._results.get(cell, []))
            located = list(self._located.get(cell, []))
        cx, cy = cell_centre(cell, snap.pitch)
        lines = [f'Cell ({cell[0]}, {cell[1]}), centre ({cx:.2f}, {cy:.2f}) m']
        lines.append(f'Scene (perception cell map): {snap.cell_texts.get(cell, "-")}')
        flags = []
        if cell in snap.stairs_cells:
            flags.append('stairs (mission_nav)')
        if cell in snap.terrain_cells:
            flags.append('terrain (mission_nav)')
        for a, b in snap.curtain_sides:
            if cell in (a, b):
                flags.append(f'curtain side {a}-{b} (mission_nav)')
        if snap.final_boundary and cell == snap.final_boundary[0]:
            flags.append('FINAL cell (mission_nav)')
        if flags:
            lines.append('Mission_nav: ' + '; '.join(flags))
        for t in tasks:
            if getattr(t, 'cell', None) == cell:
                lines.append(f'Task {t.task_id}: {t.task_type} {t.label} {t.scene_type} '
                             f'{t.status_name} score {t.score:.2f}')
        for h in snap.hints:
            if cell in (h.near, h.far):
                lines.append(f'Hint {h.hint_id}: {h.kind_name} near {h.near} far {h.far} '
                             f'conf {h.confidence:.2f} seen {h.count}x, '
                             f'{now - h.received_at:.0f} s ago')
        for a in snap.attention:
            if a.target == cell:
                lines.append(f'Attention {a.request_id}: {a.type_name} prio {a.priority} '
                             f'expires in {a.expires_at - now:.0f} s: {a.reason}')
        lines.append(f'Scene results ({len(results)}):')
        for r in reversed(results):
            if r.get('success'):
                lines.append(
                    f"  {r.get('backend', '?')}: {r.get('scene_type', '?')} "
                    f"objects {r.get('objects', [])} hazards {r.get('hazards', [])} "
                    f"person {r.get('person')} qr {r.get('qr')} "
                    f"conf {r.get('confidence', 0):.2f} {r.get('latency_s', 0):.1f} s")
            else:
                lines.append(f"  {r.get('backend', '?')}: FAILED {r.get('error', '')}")
        lines.append(f'Located detections ({len(located)}, newest first):')
        for d in reversed(located):
            ok = '' if d.get('valid', True) else f" REJECTED {d.get('reason', '')}"
            lines.append(f"  {d.get('camera', '?')} {d.get('class_name', '?')} "
                         f"{d.get('score', 0):.2f} range {d.get('range_m', 0):.1f} m{ok}")
        return lines
