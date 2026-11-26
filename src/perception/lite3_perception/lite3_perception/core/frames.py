"""
Frame buffers matched by image stamp, and request mosaics (spec 6.3, 10.2).

ROS-free. A StampBuffer (thread-safe) keeps items per camera for a time
window, measured in image stamps (so bag replay and live behave the same),
and finds them by stamp, never by arrival order: detections can arrive
hundreds of milliseconds after their frame. mosaic() tiles a cell's views
into request images within the course server's 1024 x 768.
"""

import math
import threading
from collections import deque
from dataclasses import dataclass
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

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
        """Return the item with this stamp, or None if it is not kept."""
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


# Mosaics (spec 10.2, P4) ---------------------------------------------------

def fit(img: np.ndarray, max_w: int, max_h: int) -> np.ndarray:
    """Scale an image down (never up) to fit max_w x max_h, keeping aspect."""
    h, w = img.shape[:2]
    scale = min(max_w / w, max_h / h, 1.0)
    if scale >= 1.0:
        return img
    size = (max(1, int(w * scale)), max(1, int(h * scale)))
    return cv2.resize(img, size, interpolation=cv2.INTER_AREA)


def grid_shape(n: int) -> Tuple[int, int]:
    """Rows and columns for n views: one row up to 2, then 2 x 2, ..."""
    if n <= 2:
        return 1, max(n, 1)
    cols = int(math.ceil(math.sqrt(n)))
    return int(math.ceil(n / cols)), cols


def mosaic(views: Sequence[Tuple[str, np.ndarray]], layout: str,
           max_w: int = 1024, max_h: int = 768, pad: int = 4,
           background: int = 40) -> List[Tuple[List[str], np.ndarray]]:
    """
    Tile camera views into request images within max_w x max_h (10.2).

    layout 'grid': one image with every view, each scaled to its tile and
    centred, in the given order; 'per_camera': one image per view. Returns
    (camera names, BGR image) per request image; [] for no views.
    """
    views = [(n, img if img.ndim == 3 else cv2.cvtColor(img,
                                                        cv2.COLOR_GRAY2BGR))
             for n, img in views]
    if not views:
        return []
    if layout == 'per_camera':
        return [([n], fit(img, max_w, max_h)) for n, img in views]
    if layout != 'grid':
        raise ValueError(f'unknown mosaic layout {layout!r}')
    if len(views) == 1:
        return [([views[0][0]], fit(views[0][1], max_w, max_h))]
    rows, cols = grid_shape(len(views))
    tile_w = (max_w - pad * (cols - 1)) // cols
    tile_h = (max_h - pad * (rows - 1)) // rows
    tiles = [fit(img, tile_w, tile_h) for _, img in views]
    # Shrink the canvas to the tiles actually used.
    col_w = [max(t.shape[1] for t in tiles[c::cols]) for c in range(cols)]
    row_h = [max(t.shape[0] for t in tiles[r * cols:(r + 1) * cols])
             for r in range(rows)]
    canvas = np.full((sum(row_h) + pad * (rows - 1),
                      sum(col_w) + pad * (cols - 1), 3), background, np.uint8)
    for i, t in enumerate(tiles):
        r, c = divmod(i, cols)
        x0 = sum(col_w[:c]) + pad * c + (col_w[c] - t.shape[1]) // 2
        y0 = sum(row_h[:r]) + pad * r + (row_h[r] - t.shape[0]) // 2
        canvas[y0:y0 + t.shape[0], x0:x0 + t.shape[1]] = t
    return [([n for n, _ in views], canvas)]


# Frame choice and the open-view check (spec 10.2, P6) ----------------------

class RateRing:
    """
    Per-camera ring of (stamp, item) over window_s of image time.

    Unlike StampBuffer it answers time-window queries; the caller gates
    what it puts in (a few frames per second), so raw frames do not fill
    memory.
    """

    def __init__(self, window_s: float) -> None:
        """Create empty rings."""
        self._window = window_s
        self._items: Dict[str, Deque[Tuple[float, Any]]] = {}
        self._lock = threading.Lock()

    def put(self, camera: str, stamp: float, item: Any) -> None:
        """Add an item; drop items older than the window."""
        with self._lock:
            q = self._items.setdefault(camera, deque())
            if q and stamp < q[-1][0]:
                q.clear()
            q.append((stamp, item))
            while q and q[0][0] < stamp - self._window:
                q.popleft()

    def newest(self, camera: str) -> Optional[float]:
        """Stamp of the camera's newest item, or None."""
        with self._lock:
            q = self._items.get(camera)
            return q[-1][0] if q else None

    def around(self, camera: str, t: float, half_window: float
               ) -> List[Tuple[float, Any]]:
        """Items with |stamp - t| <= half_window; the oldest kept if none."""
        with self._lock:
            q = list(self._items.get(camera, ()))
        hits = [(s, i) for s, i in q if abs(s - t) <= half_window]
        if hits or not q:
            return hits
        # The moment has left the buffer: use the oldest frames (10.1).
        return [q[0]] if q[0][0] > t else []


def angular_rate_at(imu: Sequence[Tuple[float, float]], t: float) -> float:
    """|omega| of the IMU sample nearest t; 0 with no samples."""
    if not imu:
        return 0.0
    return min(imu, key=lambda s: abs(s[0] - t))[1]


def sharpness(img: np.ndarray) -> float:
    """Variance of the Laplacian (higher is sharper)."""
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def tilt_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    """
    Tilt of a frame's z axis from its parent's, in degrees.

    For base_footprint -> base_link this is the body's combined roll and
    pitch: 29 deg when the robot stopped leaning on 2026-11-26, the
    cameras then on the floor or over the walls.
    """
    n = qx * qx + qy * qy + qz * qz + qw * qw
    if n <= 0.0:
        return 0.0
    c = 1.0 - 2.0 * (qx * qx + qy * qy) / n
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def choose_frame(candidates: Sequence[Tuple[float, Any]],
                 imu: Sequence[Tuple[float, float]],
                 decode=lambda item: item) -> Optional[Tuple[float, Any]]:
    """
    Pick the frame with the lowest IMU angular rate, then sharpness (10.2).

    candidates: (stamp, item); decode(item) gives the image, called only
    to break ties.
    """
    if not candidates:
        return None
    rates = [(round(angular_rate_at(imu, s), 3), s, i)
             for s, i in candidates]
    best_rate = min(r for r, _, _ in rates)
    tied = [(s, i) for r, s, i in rates if r == best_rate]
    if len(tied) == 1:
        return tied[0]
    return max(tied, key=lambda si: sharpness(decode(si[1])))


@dataclass(frozen=True)
class OccGrid:
    """An occupancy grid (nav_msgs/OccupancyGrid values, row-major)."""

    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    width: int
    height: int
    data: Sequence[int]


def make_grid(resolution: float, origin_x: float, origin_y: float,
              origin_yaw: float, width: int, height: int, data: Any,
              max_cells: int) -> Optional[OccGrid]:
    """
    Build an OccGrid holding the values as one int8 array (1 byte per cell).

    None if the grid has more than max_cells cells: a map that large is a
    SLAM failure (the arena is about 10 m across), and keeping it would
    cost hundreds of MB per map message.
    """
    if width * height > max_cells:
        return None
    try:
        values = np.frombuffer(data, dtype=np.int8)    # array('b'), bytes
    except TypeError:
        values = np.asarray(data, dtype=np.int8)       # a list
    if values.size != width * height:
        return None
    return OccGrid(resolution, origin_x, origin_y, origin_yaw, width, height,
                   values)


def first_occupied(grid: OccGrid, x: float, y: float, yaw: float,
                   max_range_m: float, occupied: int = 50) -> Optional[float]:
    """
    Distance along a ray to the first occupied grid cell.

    Ray-casts in the grid's frame from (x, y) along yaw for max_range_m.
    Returns the distance of the first cell with a value of at least
    occupied, math.inf if there is none (or the ray leaves the grid first),
    and None if (x, y) is outside the grid.
    """
    c, s = math.cos(-grid.origin_yaw), math.sin(-grid.origin_yaw)
    gx0 = c * (x - grid.origin_x) - s * (y - grid.origin_y)
    gy0 = s * (x - grid.origin_x) + c * (y - grid.origin_y)
    a = yaw - grid.origin_yaw
    step = grid.resolution / 2.0
    n = int(max_range_m / step) + 1
    for k in range(n + 1):
        d = k * step
        gx, gy = gx0 + d * math.cos(a), gy0 + d * math.sin(a)
        i, j = int(math.floor(gx / grid.resolution)), \
            int(math.floor(gy / grid.resolution))
        if not (0 <= i < grid.width and 0 <= j < grid.height):
            return None if k == 0 else math.inf
        if grid.data[j * grid.width + i] >= occupied:
            return d
    return math.inf


def view_is_open(grid: OccGrid, x: float, y: float, yaw: float,
                 max_range_m: float, occupied: int = 50) -> Optional[bool]:
    """
    Whether a camera at (x, y) looking along yaw sees no wall (10.2).

    Ray-casts in the grid's frame for max_range_m; True if no occupied
    cell lies on the ray (the view looks through an opening), False if one
    does, None if the camera is outside the grid (cannot tell).
    """
    hit = first_occupied(grid, x, y, yaw, max_range_m, occupied)
    return None if hit is None else math.isinf(hit)


def cell_exit_distance(x: float, y: float, yaw: float,
                       cell: Tuple[int, int], pitch: float) -> float:
    """
    Distance along yaw from (x, y) to where the ray leaves a cell (arena).

    The cell is the square of side pitch around (cell * pitch); 0 if the
    point is outside it.
    """
    half = pitch / 2.0
    cx, cy = cell[0] * pitch, cell[1] * pitch
    if abs(x - cx) > half or abs(y - cy) > half:
        return 0.0
    out = math.inf
    for pos, centre, d in ((x, cx, math.cos(yaw)), (y, cy, math.sin(yaw))):
        if abs(d) < 1e-9:
            continue
        edge = centre + math.copysign(half, d)
        out = min(out, (edge - pos) / d)
    return max(0.0, out)


def ray_cell_exit(x: float, y: float, yaw: float, cell: Tuple[int, int],
                  pitch: float) -> float:
    """
    Distance along yaw from (x, y) to where the ray leaves a cell (arena).

    As cell_exit_distance, but the start may be outside the cell (a
    neighbour query, spec 10.1): 0 if the ray misses the cell.
    """
    half = pitch / 2.0
    lo, hi = 0.0, math.inf
    for pos, centre, d in ((x, cell[0] * pitch, math.cos(yaw)),
                           (y, cell[1] * pitch, math.sin(yaw))):
        a, b = centre - half - pos, centre + half - pos
        if abs(d) < 1e-9:
            if a > 0.0 or b < 0.0:
                return 0.0
            continue
        t0, t1 = sorted((a / d, b / d))
        lo, hi = max(lo, t0), min(hi, t1)
    return hi if hi > lo else 0.0


def blind_point(x: float, y: float, z: float, yaw: float,
                cell: Tuple[int, int], pitch: float
                ) -> Tuple[float, float, float]:
    """Where a camera at (x, y, z) looking along yaw leaves the cell."""
    d = cell_exit_distance(x, y, yaw, cell, pitch)
    return (x + d * math.cos(yaw), y + d * math.sin(yaw), z)


def point_in_view(x: float, y: float, yaw: float, hfov_deg: float,
                  px: float, py: float) -> bool:
    """Return True if (px, py) is within half the HFOV of the camera's yaw."""
    if math.hypot(px - x, py - y) < 1e-6:
        return True
    off = math.atan2(py - y, px - x) - yaw
    off = (off + math.pi) % (2.0 * math.pi) - math.pi
    return abs(off) <= math.radians(hfov_deg) / 2.0
