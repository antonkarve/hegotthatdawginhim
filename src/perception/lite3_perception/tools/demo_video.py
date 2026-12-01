#!/usr/bin/env python3
r"""
Render the perception demo video from a walk bag and a demo replay.

Inputs: the walk bag (cameras, lidar, /tf, /map), the outputs bag recorded
by tools/demo_replay.sh (detections, scene boxes, located detections, QR,
scene requests and results, hints, attention, reports, submissions), the
walk's truth folder (arena, side-camera mounts) and a segment list (YAML,
tools/demo_walkB.yaml). Frames are drawn at bag time, so nothing depends
on the speed of the machine.

Frame: chapter and caption bar; left | front | right cameras with detector
boxes (solid), VLM scene boxes (dashed) and the lidar points inside them;
a top-down arena map (cells and scenes, robot, lidar slice, camera views,
rays to located detections, hints, attention requests, reports); an event
feed with the latest cell query; task status along the bottom.

Usage (workspace sourced):
  python3 tools/demo_video.py --bag bags/walk_cells_B_2026-11-23 \
      --outputs ~/perception_logs/<run>/outputs \
      --truth docs/perception/truth/walk_cells_B_2026-11-23 \
      --edl tools/demo_walkB.yaml --out demo.mp4 [--only N]
"""

import argparse
import bisect
import math
import os
import sys
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from lite3_perception.core.extrinsics import load as load_extrinsics
from lite3_perception.core.extrinsics import static_frames
from lite3_perception.core.images import decode_compressed
from lite3_perception.core.projection import (
    apply, CameraModel, invert, make_transform)
from lite3_perception.core.tf_tree import StaticTree

W, H = 1920, 1080
BAR_H = 70
CAM_Y, CAM_H = 74, 352
LOW_Y = CAM_Y + CAM_H + 8
FOOT_H = 46
LOW_H = H - LOW_Y - FOOT_H - 4
MAP_W = 930
FEED_X = MAP_W + 8

CAMERAS = {
    'left': (['/bag/cam_left/image_raw/compressed',
              '/cam_left/image_raw/compressed'], '/cam_left/camera_info',
             'cam_left_optical_frame'),
    'front': (['/camera/color/image_raw/compressed'],
              '/camera/color/camera_info', 'camera_color_optical_frame'),
    'right': (['/bag/cam_right/image_raw/compressed',
               '/cam_right/image_raw/compressed'], '/cam_right/camera_info',
              'cam_right_optical_frame'),
}
ORDER = ('left', 'front', 'right')

# BGR
CLASS_COLOURS = {
    'survivor': (60, 200, 255), 'qr_code': (255, 80, 255),
    'curtain': (255, 190, 60), 'stairs': (80, 230, 80),
    'uneven_terrain': (40, 140, 255), 'slots': (200, 120, 255),
    'final_tape': (60, 60, 255),
}
VLM_COLOUR = (255, 255, 0)
HAZARD_COLOUR = (80, 80, 255)
CAM_COLOURS = {'left': (255, 170, 90), 'front': (230, 230, 230),
               'right': (110, 220, 120)}
SCENE_COLOURS = {
    'kitchen': (80, 160, 255), 'market': (90, 210, 255),
    'workshop': (200, 160, 110), 'clinic': (200, 200, 255),
    'cleaning_room': (230, 220, 120),
}
STATE_NAMES = {0: 'UNKNOWN', 1: 'EXPLORING', 2: 'APPROACHING',
               3: 'ON STAIRS', 4: 'ON TERRAIN', 5: 'PUSHING CURTAIN',
               6: 'FINISHING', 7: 'PAUSED', 8: 'MANUAL', 9: 'LAUNCH ALIGN'}
STATUS_NAMES = {0: 'none', 1: 'pending', 2: 'accepted', 3: 'rejected',
                4: 'failing', 5: 'invalid', 6: 'submitted'}
HINT_NAMES = {1: 'curtain', 2: 'stairs', 3: 'terrain', 4: 'slots',
              5: 'final tape'}
FONT = cv2.FONT_HERSHEY_SIMPLEX
# Map layers a segment can switch on with `layers:` (all when omitted).
ALL_LAYERS = ('occupancy', 'grid', 'scenes', 'trail', 'robot', 'lidar',
              'wedges', 'rays', 'dots', 'hints', 'attention', 'reports')
FEED_PARTS = ('cellmap', 'query', 'events')


def seg_layers(seg: dict) -> set:
    """Return the map layers a segment shows."""
    return set(seg.get('layers', ALL_LAYERS))


def class_ok(name: str, prefixes: Optional[Sequence[str]]) -> bool:
    """Check a class name against a segment's class prefixes (none: all)."""
    if not prefixes:
        return True
    return any(name == p or name.startswith(p) for p in prefixes)


BG = (24, 24, 28)
PANEL = (36, 36, 42)
GREY = (150, 150, 155)


def stamp_s(header) -> float:
    """Header stamp in seconds."""
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def text(img, s, xy, scale=0.5, colour=(235, 235, 235), thick=1,
         bg=None) -> int:
    """Draw a string, optionally on a filled box; return its width."""
    (w, h), base = cv2.getTextSize(s, FONT, scale, thick)
    x, y = int(xy[0]), int(xy[1])
    if bg is not None:
        cv2.rectangle(img, (x - 3, y - h - 4), (x + w + 3, y + base + 1),
                      bg, -1)
    cv2.putText(img, s, (x, y), FONT, scale, colour, thick, cv2.LINE_AA)
    return w


def dashed_rect(img, p1, p2, colour, thick=2, dash=10) -> None:
    """Draw a dashed rectangle."""
    (x1, y1), (x2, y2) = p1, p2
    for a, b in (((x1, y1), (x2, y1)), ((x2, y1), (x2, y2)),
                 ((x2, y2), (x1, y2)), ((x1, y2), (x1, y1))):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(length // dash))
        for i in range(0, n, 2):
            s, e = i / n, min(1.0, (i + 1) / n)
            cv2.line(img, (int(a[0] + (b[0] - a[0]) * s),
                           int(a[1] + (b[1] - a[1]) * s)),
                     (int(a[0] + (b[0] - a[0]) * e),
                      int(a[1] + (b[1] - a[1]) * e)), colour, thick,
                     cv2.LINE_AA)


def wrap(s: str, width: int) -> List[str]:
    """Wrap a line to at most width characters."""
    out, line = [], ''
    for word in s.split():
        if len(line) + len(word) + 1 > width and line:
            out.append(line)
            line = word
        else:
            line = f'{line} {word}'.strip()
    if line:
        out.append(line)
    return out


def yaw_matrix(xyz: Sequence[float], yaw_deg: float) -> np.ndarray:
    """4 x 4 transform from a translation and a yaw."""
    h = math.radians(yaw_deg) / 2.0
    return make_transform(list(xyz), [0.0, 0.0, math.sin(h), math.cos(h)])


def open_bag(path: str, topics: Optional[Sequence[str]] = None):
    """Open a bag; return (reader, {topic: type})."""
    info = rosbag2_py.Info().read_metadata(path, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(
        uri=path, storage_id=info.storage_identifier),
        rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topics is not None:
        reader.set_filter(rosbag2_py.StorageFilter(
            topics=[t for t in topics if t in types]))
    return reader, types


def cloud_xyz(msg) -> np.ndarray:
    """x, y, z of a PointCloud2 with float32 x, y, z fields."""
    offs = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    buf = np.frombuffer(bytes(msg.data), np.uint8).reshape(n, msg.point_step)
    cols = [buf[:, offs[k]:offs[k] + 4].copy().view(np.float32)[:, 0]
            for k in ('x', 'y', 'z')]
    pts = np.stack(cols, axis=1)
    return pts[np.isfinite(pts).all(axis=1)]


# ----------------------------------------------------------------- outputs

@dataclass
class Box:
    """A box in source-image pixels."""

    camera: str
    stamp: float
    cls: str
    score: float
    x1: float
    y1: float
    x2: float
    y2: float


@dataclass
class Outputs:
    """Everything perception published during the replay."""

    boxes: Dict[str, List[Box]] = field(default_factory=dict)
    vlm: Dict[str, List[Box]] = field(default_factory=dict)
    located: List[Tuple[float, object]] = field(default_factory=list)
    qr: List[Tuple[float, object]] = field(default_factory=list)
    requests: List[Tuple[float, object]] = field(default_factory=list)
    results: List[Tuple[float, object]] = field(default_factory=list)
    hints: List[Tuple[float, object]] = field(default_factory=list)
    attention: List[Tuple[float, object]] = field(default_factory=list)
    reports: List[Tuple[float, object]] = field(default_factory=list)
    submissions: List[Tuple[float, object]] = field(default_factory=list)
    states: List[Tuple[float, int]] = field(default_factory=list)
    cell_maps: List[Tuple[float, object]] = field(default_factory=list)


def _boxes(msg, camera: str) -> List[Box]:
    out = []
    t = stamp_s(msg.header)
    for d in msg.detections:
        if not d.results:
            continue
        h = d.results[0].hypothesis
        c, s = d.bbox.center.position, d.bbox
        out.append(Box(camera, t, h.class_id, float(h.score),
                       c.x - s.size_x / 2, c.y - s.size_y / 2,
                       c.x + s.size_x / 2, c.y + s.size_y / 2))
    return out


def read_outputs(path: str) -> Outputs:
    """Read the replay's outputs bag; event times are bag (sim) seconds."""
    reader, types = open_bag(path)
    msgs, clock = [], []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == '/clock':
            m = deserialize_message(data, get_message(types[topic]))
            clock.append((t_ns / 1e9, m.clock.sec + m.clock.nanosec * 1e-9))
        else:
            msgs.append((topic, data, t_ns / 1e9))
    if not clock:
        raise SystemExit('outputs bag has no /clock')
    recv, sim = np.array(clock).T

    def at(t):
        return float(np.interp(t, recv, sim))

    out = Outputs()
    for topic, data, t in msgs:
        m = deserialize_message(data, get_message(types[topic]))
        when = at(t)
        if topic.startswith('/perception/detections/'):
            cam = topic.rsplit('/', 1)[1]
            out.boxes.setdefault(cam, []).append(_boxes(m, cam))
        elif topic.startswith('/perception/scene_boxes/'):
            cam = topic.rsplit('/', 1)[1]
            out.vlm.setdefault(cam, []).append(_boxes(m, cam))
        elif topic == '/perception/located':
            out.located.append((when, m))
        elif topic == '/perception/qr':
            out.qr.append((when, m))
        elif topic == '/perception/scene_requests':
            out.requests.append((when, m))
        elif topic == '/perception/scene_results':
            out.results.append((when, m))
        elif topic == '/perception/hints':
            out.hints.append((when, m))
        elif topic == '/perception/attention':
            out.attention.append((when, m))
        elif topic == '/reports':
            out.reports.append((when, m))
        elif topic == '/perception/task_submissions':
            out.submissions.append((when, m))
        elif topic == '/mission/state':
            out.states.append((when, int(m.state)))
        elif topic == '/perception/debug/cell_map':
            out.cell_maps.append((when, m))
    for d in (out.boxes, out.vlm):
        for cam in d:
            d[cam] = sorted((b for b in d[cam] if b), key=lambda bs:
                            bs[0].stamp)
    return out


def before(items: List[Tuple[float, object]], t: float) -> list:
    """Items with time <= t (items sorted by time)."""
    i = bisect.bisect_right([x[0] for x in items], t)
    return items[:i]


def frame_boxes(groups: List[List[Box]], stamp: float,
                tol: float) -> List[Box]:
    """Return the box group whose image stamp is nearest stamp, within tol."""
    if not groups:
        return []
    stamps = [g[0].stamp for g in groups]
    i = bisect.bisect_left(stamps, stamp)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(groups) and abs(stamps[j] - stamp) <= tol:
            if best is None or abs(stamps[j] - stamp) < \
                    abs(stamps[best] - stamp):
                best = j
    return groups[best] if best is not None else []


# ----------------------------------------------------------------- walk bag

class Walk:
    """Walk bag access: static tree, poses, map, images and clouds."""

    def __init__(self, bag: str, truth: str, pitch: float) -> None:
        """Read the static parts, the poses and the maps; images stream."""
        self.bag = bag
        self.pitch = pitch
        info = rosbag2_py.Info().read_metadata(bag, '')
        self.start = info.starting_time.nanoseconds / 1e9
        self.duration = info.duration.nanoseconds / 1e9
        with open(os.path.join(truth, 'truth.yaml'), encoding='utf-8') as f:
            tr = yaml.safe_load(f)
        a = tr['arena']
        self.t_map_arena = yaw_matrix(a['xyz'], a['yaw_deg'])
        self.t_arena_map = invert(self.t_map_arena)
        self.truth = tr
        self.tree = StaticTree()
        self.models: Dict[str, CameraModel] = {}
        self.dyn: Dict[Tuple[str, str], Tuple[list, list]] = {}
        self.maps: List[Tuple[float, object]] = []
        topics = ['/tf', '/tf_static', '/map'] + \
            [c[1] for c in CAMERAS.values()]
        reader, types = open_bag(bag, topics)
        self.types = types
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            m = deserialize_message(data, get_message(types[topic]))
            if topic == '/tf_static':
                for tf in m.transforms:
                    if tf.child_frame_id == 'arena':
                        continue
                    tt, q = tf.transform.translation, tf.transform.rotation
                    self.tree.add(tf.header.frame_id, tf.child_frame_id,
                                  make_transform([tt.x, tt.y, tt.z],
                                                 [q.x, q.y, q.z, q.w]))
            elif topic == '/tf':
                for tf in m.transforms:
                    key = (tf.header.frame_id, tf.child_frame_id)
                    tt, q = tf.transform.translation, tf.transform.rotation
                    ts, ms = self.dyn.setdefault(key, ([], []))
                    ts.append(stamp_s(tf.header))
                    ms.append(make_transform([tt.x, tt.y, tt.z],
                                             [q.x, q.y, q.z, q.w]))
            elif topic == '/map':
                self.maps.append((t_ns / 1e9, m))
            else:
                cam = next(c for c, v in CAMERAS.items() if v[1] == topic)
                if cam not in self.models:
                    self.models[cam] = CameraModel.from_camera_info(
                        m.width, m.height, list(m.k), list(m.d),
                        m.distortion_model)
        for key, (ts, ms) in self.dyn.items():
            order = np.argsort(ts)
            self.dyn[key] = ([ts[i] for i in order], [ms[i] for i in order])
        ext = os.path.join(truth, 'extrinsics.yaml')
        if os.path.isfile(ext):
            parent, mounts = load_extrinsics(ext)
            for f in static_frames(parent, mounts):
                self.tree.add(f.parent, f.child,
                              make_transform(f.translation, f.quaternion))
        self.image_topics = {
            cam: next((t for t in v[0] if t in types), None)
            for cam, v in CAMERAS.items()}
        self._reader = None
        self._pending = None
        self.latest: Dict[str, Tuple[float, bytes]] = {}
        self.clouds: deque = deque()

    def _lookup(self, key, t: float) -> Optional[np.ndarray]:
        ts, ms = self.dyn.get(key, ([], []))
        if not ts:
            return None
        i = bisect.bisect_right(ts, t) - 1
        return ms[max(i, 0)]

    def arena_base(self, t: float) -> Optional[np.ndarray]:
        """Return arena -> base_link at time t (latest transforms)."""
        a = self._lookup(('map', 'odom'), t)
        b = self._lookup(('odom', 'base_link'), t)
        if a is None or b is None:
            return None
        return self.t_arena_map @ a @ b

    def map_at(self, t: float):
        """Return the newest /map at or before t."""
        items = before(self.maps, t)
        return items[-1][1] if items else None

    def seek(self, t: float) -> None:
        """Restart image and cloud streaming at bag time t (absolute s)."""
        topics = [x for x in self.image_topics.values() if x] + \
            ['/livox/points']
        self._reader, _ = open_bag(self.bag, topics)
        self._reader.seek(int((t - 2.0) * 1e9))
        self._pending = None
        self.latest.clear()
        self.clouds.clear()

    def advance(self, t: float) -> None:
        """Consume messages recorded up to bag time t."""
        if self._reader is None:
            self.seek(t)
        while True:
            if self._pending is None:
                if not self._reader.has_next():
                    return
                self._pending = self._reader.read_next()
            topic, data, t_ns = self._pending
            if t_ns / 1e9 > t:
                return
            self._pending = None
            if topic == '/livox/points':
                m = deserialize_message(data, get_message(self.types[topic]))
                self.clouds.append((stamp_s(m.header), m.header.frame_id,
                                    cloud_xyz(m)))
                while self.clouds and self.clouds[0][0] < t - 1.0:
                    self.clouds.popleft()
            else:
                cam = next(c for c, v in self.image_topics.items()
                           if v == topic)
                m = deserialize_message(data, get_message(self.types[topic]))
                self.latest[cam] = (stamp_s(m.header), bytes(m.data))

    def cloud_near(self, stamp: float, window: float = 0.15):
        """(frame, points) of the scans within window of stamp."""
        pts = [p for s, _, p in self.clouds if abs(s - stamp) <= window]
        frame = self.clouds[-1][1] if self.clouds else 'livox_frame'
        return frame, (np.vstack(pts) if pts else np.zeros((0, 3)))


# ----------------------------------------------------------------- drawing

class Renderer:
    """Draws one frame from the walk, the outputs and segment options."""

    def __init__(self, walk: Walk, out: Outputs, cfg: dict) -> None:
        """Prepare the map view and caches."""
        self.walk, self.out, self.cfg = walk, out, cfg
        self.pitch = walk.pitch
        self._decoded: Dict[str, Tuple[float, np.ndarray]] = {}
        self._map_cache = (None, None)
        self.cells = {tuple(c['cell']): c for c in walk.truth['cells']}
        lo = np.array(cfg.get('map_min', [-0.8, -1.8]), float)
        hi = np.array(cfg.get('map_max', [5.8, 3.8]), float)
        self.map_scale = min((MAP_W - 40) / (hi[0] - lo[0]),
                             (LOW_H - 40) / (hi[1] - lo[1]))
        span = (hi - lo) * self.map_scale
        self.map_off = np.array([(MAP_W - span[0]) / 2,
                                 (LOW_H + span[1]) / 2])
        self.map_lo = lo
        self.trail: List[Tuple[float, float, float]] = []
        for ts in np.arange(walk.start, walk.start + walk.duration, 0.25):
            p = walk.arena_base(ts)
            if p is not None:
                self.trail.append((ts, p[0, 3], p[1, 3]))
        self.located_flat = []
        for t, arr in out.located:
            for d in arr.detections:
                self.located_flat.append((t, d))
        self.result_by_req = {}
        for t, r in out.results:
            if r.success and r.backend == 'cloud':
                self.result_by_req.setdefault(r.request_id, (t, r))
        self.events = self._events()

    # --- helpers
    def mp(self, x: float, y: float) -> Tuple[int, int]:
        """Arena metres -> map panel pixels."""
        return (int(self.map_off[0] + (x - self.map_lo[0]) * self.map_scale),
                int(self.map_off[1] - (y - self.map_lo[1]) * self.map_scale))

    def cell_of(self, x: float, y: float) -> Tuple[int, int]:
        """Cell index of an arena point."""
        return (int(round(x / self.pitch)), int(round(y / self.pitch)))

    def image(self, cam: str) -> Tuple[Optional[float], Optional[np.ndarray]]:
        """Latest decoded image of a camera."""
        if cam not in self.walk.latest:
            return None, None
        s, data = self.walk.latest[cam]
        cached = self._decoded.get(cam)
        if cached is None or cached[0] != s:
            self._decoded[cam] = (s, decode_compressed(data))
        return self._decoded[cam]

    def _events(self) -> List[Tuple[float, str, str, Tuple[int, int, int]]]:
        """(time, kind, line, colour) for the feed."""
        ev = []
        for t, r in self.result_by_req.values():
            if r.scene_type == 'none' and not r.hazard_labels and \
                    not r.object_labels:
                continue
            items = ', '.join(list(r.object_labels) + list(r.hazard_labels))
            ev.append((t, 'VLM', f'cell ({r.cell_x},{r.cell_y}): '
                       f'{r.scene_type}' + (f' | {items}' if items else '') +
                       (' | person' if r.printed_person_visible else ''),
                       VLM_COLOUR))
        seen = set()
        for t, q in self.out.qr:
            if q.text in seen:
                continue
            seen.add(q.text)
            ev.append((t, 'QR', f'{q.camera}: "{q.text}"',
                       CLASS_COLOURS['qr_code']))
        hseen = set()
        for t, h in self.out.hints:
            if h.hint_id in hseen:
                continue
            hseen.add(h.hint_id)
            ev.append((t, 'HINT', f'{HINT_NAMES.get(h.kind, "?")} at cell '
                       f'({h.near_cell_x},{h.near_cell_y}) -> mission_nav',
                       (120, 220, 255)))
        lo = np.array(self.cfg.get('map_min', [-0.8, -1.8]), float)
        hi = np.array(self.cfg.get('map_max', [5.8, 3.8]), float)
        for t, a in self.out.attention:
            # Targets outside the map view come from noisy placements.
            x, y = a.cell_x * self.pitch, a.cell_y * self.pitch
            if a.cancel or not (lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1]):
                continue
            kind = {1: 'APPROACH', 2: 'SECOND VIEW'}.get(a.type, '?')
            ev.append((t, 'ATTN', f'{kind} cell ({a.cell_x},{a.cell_y})',
                       (90, 140, 255)))
        for t, s in self.out.submissions:
            what = s.label or s.scene_type or s.message
            where = f' ({self.cell_of(s.pos_x, s.pos_y)[0]},' \
                f'{self.cell_of(s.pos_x, s.pos_y)[1]})' if s.has_pos else ''
            ev.append((t, 'TASK', f'{s.task_id} {s.task_type}: {what}'
                       f'{where}', (120, 255, 160)))
        for t, st in self.out.states:
            ev.append((t, 'STATE', STATE_NAMES.get(st, str(st)), GREY))
        return sorted(ev, key=lambda e: e[0])

    # --- the frame
    def frame(self, t: float, seg: dict) -> np.ndarray:
        """Compose the full frame at bag time t (absolute seconds)."""
        img = np.full((H, W, 3), BG, np.uint8)
        self._bar(img, t, seg)
        self._cameras(img, t, seg)
        low = img[LOW_Y:LOW_Y + LOW_H]
        if seg.get('explain') == 'fusion':
            self._explain(low, t, seg)
        else:
            self._map(low[:, :MAP_W], t, seg)
            self._feed(low[:, FEED_X:], t, seg)
        if seg.get('footer', True):
            self._footer(img, t)
        else:
            cv2.rectangle(img, (0, H - FOOT_H), (W, H), (16, 16, 20), -1)
        return img

    def _bar(self, img, t, seg) -> None:
        cv2.rectangle(img, (0, 0), (W, BAR_H - 2), (16, 16, 20), -1)
        text(img, seg.get('chapter', ''), (18, 30), 0.85, (255, 255, 255), 2)
        cap = seg.get('caption', '')
        if seg.get('caption_events'):
            recent = [e for e in self.events
                      if t - float(seg.get('caption_window_s', 8.0)) <= e[0]
                      <= t and e[1] != 'STATE']
            if recent:
                et, kind, line, _ = recent[-1]
                cap = f'{et - self.walk.start:5.1f} s  {kind}: {line}'
        if cap:
            text(img, cap, (18, 60), 0.62, (210, 225, 255), 1)
        rel = t - self.walk.start
        text(img, f'bag t = {rel:6.1f} s', (W - 470, 30), 0.6, GREY)
        sp = seg.get('speed', 1.0)
        if seg.get('type') == 'freeze':
            text(img, 'paused', (W - 470, 58), 0.55, (120, 200, 255))
        elif sp != 1.0:
            text(img, f'x{sp:g}', (W - 470, 58), 0.55, (120, 200, 255))
        st = before(self.out.states, t)
        name = STATE_NAMES.get(st[-1][1], '?') if st else 'UNKNOWN'
        colour = (60, 160, 60) if name in ('EXPLORING', 'APPROACHING') else \
            (40, 140, 220)
        (w, _), _ = cv2.getTextSize(name, FONT, 0.7, 2)
        cv2.rectangle(img, (W - 18 - w - 20, 12), (W - 18, 50), colour, -1)
        text(img, name, (W - 18 - w - 10, 40), 0.7, (255, 255, 255), 2)
        text(img, 'mission state', (W - 18 - w - 150, 38), 0.5, GREY)

    def _cameras(self, img, t, seg) -> None:
        widths = {'left': 0, 'front': 0, 'right': 0}
        aspects = {}
        for cam in ORDER:
            m = self.walk.models.get(cam)
            aspects[cam] = (m.width / m.height) if m else (16 / 9)
            widths[cam] = int(CAM_H * aspects[cam])
        total = sum(widths.values()) + 16
        x = max(0, (W - total) // 2)
        self.cam_rects = {}
        for cam in ORDER:
            w = widths[cam]
            panel = self.camera_panel(cam, t, seg, (w, CAM_H))
            img[CAM_Y:CAM_Y + CAM_H, x:x + w] = panel
            self.cam_rects[cam] = (x, CAM_Y, w, CAM_H)
            x += w + 8

    def camera_panel(self, cam, t, seg, size,
                     focus: Optional[object] = None) -> np.ndarray:
        """One camera, scaled to size, with boxes, points and labels."""
        w, h = size
        s, src = self.image(cam)
        if src is None:
            panel = np.full((h, w, 3), PANEL, np.uint8)
            text(panel, f'{cam}: no image', (20, h // 2), 0.7, GREY)
            return panel
        sh, sw = src.shape[:2]
        model = self.walk.models.get(cam)
        mw, mh = (model.width, model.height) if model else (sw, sh)
        panel = cv2.resize(src, (w, h), interpolation=cv2.INTER_AREA)
        sx, sy = w / mw, h / mh
        det = frame_boxes(self.out.boxes.get(cam, []), s, 0.06)
        if focus is not None:
            fx, fy = focus.bbox.center.position.x, focus.bbox.center.position.y
            det = [b for b in det if abs((b.x1 + b.x2) / 2 - fx) < 4 and
                   abs((b.y1 + b.y2) / 2 - fy) < 4] or [Box(
                       cam, s, focus.class_name, focus.score,
                       fx - focus.bbox.size_x / 2, fy - focus.bbox.size_y / 2,
                       fx + focus.bbox.size_x / 2, fy + focus.bbox.size_y / 2)]
        vlm = [] if seg.get('no_vlm') else \
            frame_boxes(self.out.vlm.get(cam, []), s, 0.5)
        if seg.get('no_detector'):
            det = []
        classes = seg.get('classes')
        det = [b for b in det if class_ok(b.cls, classes)]
        vlm = [b for b in vlm if class_ok(b.cls, classes)]
        located = self._located_for(cam, s)
        points = seg.get('points', 'boxes')
        if points != 'none' and model is not None:
            self._points(panel, cam, s, det + vlm, points, sx, sy, model,
                         focus)
        for b in det:
            c = CLASS_COLOURS.get(b.cls, (200, 200, 200))
            p1, p2 = (int(b.x1 * sx), int(b.y1 * sy)), \
                (int(b.x2 * sx), int(b.y2 * sy))
            cv2.rectangle(panel, p1, p2, c, 2, cv2.LINE_AA)
            text(panel, f'{b.cls} {b.score:.2f}', (p1[0] + 2, p1[1] - 4),
                 0.45, (0, 0, 0), 1, bg=c)
            self._loc_label(panel, located, b, sx, sy, p1, p2, c)
        for b in vlm:
            parts = b.cls.split(':')
            label = parts[1] if len(parts) > 1 else b.cls
            scene = parts[2] if len(parts) > 2 else ''
            c = HAZARD_COLOUR if self._is_hazard(label) else VLM_COLOUR
            p1, p2 = (int(b.x1 * sx), int(b.y1 * sy)), \
                (int(b.x2 * sx), int(b.y2 * sy))
            dashed_rect(panel, p1, p2, c, 2)
            name = label.replace('_', ' ') + \
                (f' | {scene.replace("_", " ")}' if scene and
                 scene != 'none' else '')
            text(panel, 'VLM ' + name, (p1[0] + 2, p2[1] + 15), 0.42,
                 (0, 0, 0), 1, bg=c)
            self._loc_label(panel, located, b, sx, sy, p1, p2, c, below=True)
        show_qr = class_ok('qr:', seg.get('classes'))
        for _, q in before(self.out.qr, t)[-20:]:
            if show_qr and q.camera == cam and \
                    abs(stamp_s(q.header) - s) < 0.5:
                bb = q.bbox
                x0 = int((bb.center.position.x - bb.size_x / 2) * sx)
                y0 = int((bb.center.position.y + bb.size_y / 2) * sy)
                text(panel, f'QR: "{q.text}"', (x0, min(h - 8, y0 + 34)),
                     0.5, (0, 0, 0), 1, bg=CLASS_COLOURS['qr_code'])
        cv2.rectangle(panel, (0, 0), (w - 1, h - 1), CAM_COLOURS[cam], 2)
        text(panel, cam, (8, 22), 0.6, (0, 0, 0), 2, bg=CAM_COLOURS[cam])
        return panel

    def _is_hazard(self, label: str) -> bool:
        return label in ('high_voltage', 'radioactive', 'chemical',
                         'biological', 'flammable')

    def _located_for(self, cam, s) -> list:
        out = []
        for t, arr in self.out.located:
            if abs(stamp_s(arr.header) - s) > 0.4:
                continue
            out += [d for d in arr.detections if d.camera == cam and
                    abs(stamp_s(d.header) - s) < 0.06]
        return out

    def _loc_label(self, panel, located, b, sx, sy, p1, p2, c,
                   below=False) -> None:
        cx, cy = (b.x1 + b.x2) / 2, (b.y1 + b.y2) / 2
        for d in located:
            bb = d.bbox
            if abs(bb.center.position.x - cx) < 4 and \
                    abs(bb.center.position.y - cy) < 4:
                if d.has_position and d.valid:
                    cell = self.cell_of(d.position.x, d.position.y)
                    s = f'{d.range_m:.1f} m -> cell ({cell[0]},{cell[1]})'
                    col = (255, 255, 255)
                elif not d.valid:
                    s, col = f'rejected: {d.reject_reason}'[:40], GREY
                else:
                    return
                y = p2[1] + (34 if below else 16)
                text(panel, s, (p1[0] + 2, min(panel.shape[0] - 6, y)),
                     0.42, col, 1, bg=(20, 20, 20))
                return

    def _points(self, panel, cam, s, boxes, mode, sx, sy, model,
                focus) -> None:
        frame, pts = self.walk.cloud_near(s)
        if not len(pts):
            return
        optical = CAMERAS[cam][2]
        tf = self.walk.tree.lookup(optical, frame)
        if tf is None:
            return
        p = apply(tf, pts)
        uv, ok = model.project(p)
        ok &= (p[:, 2] > 0.1) & np.isfinite(uv).all(axis=1)
        uv, d = uv[ok], p[ok, 2]
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < model.width) & \
            (uv[:, 1] >= 0) & (uv[:, 1] < model.height)
        uv, d = uv[inside], d[inside]
        if mode == 'boxes':
            keep = np.zeros(len(d), bool)
            for b in boxes:
                keep |= (uv[:, 0] >= b.x1) & (uv[:, 0] <= b.x2) & \
                    (uv[:, 1] >= b.y1) & (uv[:, 1] <= b.y2)
            uv, d = uv[keep], d[keep]
            radius = 3
        else:
            radius = 2
        if not len(d):
            return
        level = np.clip(255 - d / 5.0 * 255, 0, 255).astype(np.uint8)
        colours = cv2.applyColorMap(level.reshape(-1, 1), cv2.COLORMAP_JET)
        for i in np.argsort(-d):
            cv2.circle(panel, (int(uv[i, 0] * sx), int(uv[i, 1] * sy)),
                       radius, tuple(int(v) for v in colours[i, 0]), -1)

    # --- map
    def _map_image(self, grid) -> Optional[np.ndarray]:
        """Warp the occupancy grid into the map panel."""
        if grid is None:
            return None
        if self._map_cache[0] is grid:
            return self._map_cache[1]
        g = np.array(grid.data, np.int16).reshape(grid.info.height,
                                                  grid.info.width)
        vis = np.zeros(g.shape + (3,), np.uint8)
        vis[g < 0] = (30, 30, 34)
        vis[(g >= 0) & (g < 50)] = (58, 58, 64)
        vis[g >= 50] = (210, 210, 215)
        o = grid.info.origin
        t_map_grid = make_transform(
            [o.position.x, o.position.y, o.position.z],
            [o.orientation.x, o.orientation.y, o.orientation.z,
             o.orientation.w])
        t = self.walk.t_arena_map @ t_map_grid
        r = grid.info.resolution
        # grid pixel (i, j) -> arena (x, y) -> panel pixel.
        a = np.array([[t[0, 0] * r, t[0, 1] * r, t[0, 3]],
                      [t[1, 0] * r, t[1, 1] * r, t[1, 3]]])
        s = self.map_scale
        m = np.array([[s, 0, self.map_off[0] - self.map_lo[0] * s],
                      [0, -s, self.map_off[1] + self.map_lo[1] * s]])
        aff = m @ np.vstack([a, [0, 0, 1]])
        warped = cv2.warpAffine(vis, aff, (MAP_W, LOW_H),
                                flags=cv2.INTER_NEAREST,
                                borderValue=(0, 0, 0))
        self._map_cache = (grid, warped)
        return warped

    def _map(self, panel, t, seg) -> None:
        panel[:] = PANEL
        lay = seg_layers(seg)
        map_classes = seg.get('map_classes', seg.get('classes'))
        warped = self._map_image(self.walk.map_at(t)) \
            if 'occupancy' in lay else None
        if warped is not None:
            mask = warped.any(axis=2)
            panel[mask] = warped[mask]
        p = self.pitch
        # Cell grid and scene labels (the reporter's cell map).
        maps = before(self.out.cell_maps, t)
        texts = {}
        if maps:
            for mk in maps[-1][1].markers:
                if mk.ns == 'cells' and mk.text:
                    texts[self.cell_of(mk.pose.position.x,
                                       mk.pose.position.y)] = mk.text
        lo, hi = self.map_lo, self.map_lo + np.array(
            [MAP_W - 40, LOW_H - 40]) / self.map_scale
        for i in range(int(math.floor(lo[0] / p)) - 1,
                       int(math.ceil(hi[0] / p)) + 2):
            for j in range(int(math.floor(lo[1] / p)) - 1,
                           int(math.ceil(hi[1] / p)) + 2):
                a = self.mp((i - 0.5) * p, (j + 0.5) * p)
                b = self.mp((i + 0.5) * p, (j - 0.5) * p)
                scene = texts.get((i, j), '?').split()[0]
                if 'scenes' not in lay:
                    scene = '?'
                if scene in SCENE_COLOURS:
                    over = panel.copy()
                    cv2.rectangle(over, a, b, SCENE_COLOURS[scene], -1)
                    cv2.addWeighted(over, 0.28, panel, 0.72, 0, panel)
                if 'grid' in lay:
                    cv2.rectangle(panel, a, b, (80, 80, 88), 1)
                    text(panel, f'{i},{j}', (a[0] + 4, a[1] + 14), 0.35,
                         (110, 110, 118))
                if scene in SCENE_COLOURS:
                    text(panel, scene.replace('_', ' '),
                         (a[0] + 6, b[1] - 8), 0.55, (255, 255, 255), 2)
        # Trail and robot.
        if 'trail' in lay:
            pts = [self.mp(x, y) for ts, x, y in self.trail if ts <= t]
            for a, b in zip(pts, pts[1:]):
                cv2.line(panel, a, b, (120, 120, 200), 1, cv2.LINE_AA)
        pose = self.walk.arena_base(t)
        if pose is not None:
            if 'lidar' in lay:
                self._lidar_slice(panel, pose, t)
            if 'wedges' in lay:
                self._wedges(panel, pose, t, map_classes)
        if pose is not None and 'robot' in lay:
            c = self.mp(pose[0, 3], pose[1, 3])
            yaw = math.atan2(pose[1, 0], pose[0, 0])
            tip = self.mp(pose[0, 3] + 0.3 * math.cos(yaw),
                          pose[1, 3] + 0.3 * math.sin(yaw))
            cv2.circle(panel, c, 9, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.arrowedLine(panel, c, tip, (255, 255, 255), 3,
                            cv2.LINE_AA, tipLength=0.4)
        # Located detections: dots, fresh ones with rays.
        for lt, d in self.located_flat:
            if lt > t or not (d.has_position and d.valid):
                continue
            if not class_ok(d.class_name, map_classes):
                continue
            age = t - lt
            vlm = d.class_name.startswith('vlm:')
            if vlm:
                label = d.class_name.split(':')[1]
                col = HAZARD_COLOUR if self._is_hazard(label) else VLM_COLOUR
            else:
                col = CLASS_COLOURS.get(d.class_name, (200, 200, 200))
            q = self.mp(d.position.x, d.position.y)
            if age < 0.8 and 'rays' in lay:
                o = self.mp(d.camera_position.x, d.camera_position.y)
                cv2.line(panel, o, q, col, 2, cv2.LINE_AA)
                cv2.circle(panel, q, 7, col, 2, cv2.LINE_AA)
            keep = d.class_name in ('survivor', 'qr_code') or \
                d.class_name.startswith('qr:') or \
                age < float(seg.get('dot_s', 6.0))
            if keep and 'dots' in lay:
                cv2.circle(panel, q, 3 if vlm else 4, col, -1, cv2.LINE_AA)
        if 'hints' in lay:
            self._hints(panel, t)
        if 'attention' in lay:
            self._attention(panel, t)
        if 'reports' in lay:
            self._map_reports(panel, t)
        self._legend(panel, lay, map_classes)

    def _lidar_slice(self, panel, pose, t) -> None:
        frame, pts = self.walk.cloud_near(t, 0.12)
        if not len(pts):
            return
        tf = self.walk.tree.lookup('base_link', frame)
        if tf is None:
            return
        a = apply(pose @ tf, pts)
        a = a[(a[:, 2] > 0.08) & (a[:, 2] < 0.6)]
        for x, y in a[::3, :2]:
            u, v = self.mp(x, y)
            if 0 <= u < MAP_W and 0 <= v < LOW_H:
                panel[v, u] = (90, 255, 255)

    def _wedges(self, panel, pose, t, map_classes=None) -> None:
        fresh = {d.camera for lt, d in self.located_flat
                 if 0 <= t - lt < 0.6 and d.has_position and
                 class_ok(d.class_name, map_classes)}
        over = panel.copy()
        for cam in ORDER:
            m = self.walk.models.get(cam)
            tf = self.walk.tree.lookup('base_link', CAMERAS[cam][2])
            if m is None or tf is None:
                continue
            o = pose @ tf
            fx = float(m.k[0, 0]) if hasattr(m, 'k') else m.width
            hfov = 2 * math.atan(m.width / 2 / fx)
            z = o[:3, 2]
            yaw = math.atan2(z[1], z[0])
            r = 1.3
            c = (o[0, 3], o[1, 3])
            poly = [self.mp(*c)] + [
                self.mp(c[0] + r * math.cos(yaw + a),
                        c[1] + r * math.sin(yaw + a))
                for a in np.linspace(-hfov / 2, hfov / 2, 12)]
            cv2.fillPoly(over, [np.array(poly, np.int32)], CAM_COLOURS[cam])
        alpha = 0.18
        cv2.addWeighted(over, alpha, panel, 1 - alpha, 0, panel)
        # A camera that just placed a detection gets a brighter outline.
        for cam in fresh:
            tf = self.walk.tree.lookup('base_link', CAMERAS[cam][2])
            if tf is not None:
                o = pose @ tf
                cv2.circle(panel, self.mp(o[0, 3], o[1, 3]), 6,
                           CAM_COLOURS[cam], 2, cv2.LINE_AA)

    def _hints(self, panel, t) -> None:
        drawn: List[Tuple[int, int]] = []
        latest = {}
        for ht, h in before(self.out.hints, t):
            latest[h.hint_id] = (ht, h)
        for ht, h in latest.values():
            if t - ht > 10.0:
                continue
            q = self.mp(h.position.x, h.position.y)
            name = HINT_NAMES.get(h.kind, '?')
            col = (120, 220, 255)
            if h.kind == 1:
                n = np.array([h.far_cell_x - h.near_cell_x,
                              h.far_cell_y - h.near_cell_y], float)
                perp = np.array([-n[1], n[0]]) * self.pitch * 0.45
                a = self.mp(h.position.x + perp[0], h.position.y + perp[1])
                b = self.mp(h.position.x - perp[0], h.position.y - perp[1])
                cv2.line(panel, a, b, col, 4, cv2.LINE_AA)
            else:
                cv2.drawMarker(panel, q, col, cv2.MARKER_DIAMOND, 18, 3)
            if all(abs(q[0] - a) > 120 or abs(q[1] - b) > 24
                   for a, b in drawn):
                text(panel, f'hint: {name}', (q[0] + 10, q[1] - 8), 0.45,
                     (0, 0, 0), 1, bg=col)
                drawn.append(q)

    def _attention(self, panel, t) -> None:
        live = {}
        for at_, a in before(self.out.attention, t):
            if a.cancel:
                live.pop(a.request_id, None)
            else:
                live[a.request_id] = (at_, a)
        for at_, a in live.values():
            exp = a.expires.sec + a.expires.nanosec * 1e-9
            if exp and t > exp:
                continue
            c = self.mp(a.cell_x * self.pitch, a.cell_y * self.pitch)
            if not (0 <= c[0] < MAP_W and 0 <= c[1] < LOW_H):
                continue
            r = int(self.pitch * self.map_scale * 0.42 +
                    4 * math.sin((t - at_) * 6))
            cv2.circle(panel, c, r, (90, 140, 255), 3, cv2.LINE_AA)
            kind = {1: 'APPROACH', 2: 'SECOND VIEW'}.get(a.type, '?')
            text(panel, f'attention: {kind}', (c[0] - r, c[1] + r + 16),
                 0.45, (0, 0, 0), 1, bg=(90, 140, 255))
            if a.has_point:
                cv2.drawMarker(panel, self.mp(a.point.x, a.point.y),
                               (90, 140, 255), cv2.MARKER_CROSS, 14, 2)

    def _map_reports(self, panel, t) -> None:
        latest = {}
        for rt, r in before(self.out.reports, t):
            latest[r.task_id] = r
        by_cell: Dict[Tuple[int, int], List[str]] = {}
        for r in latest.values():
            if r.has_cell and r.status != 0:
                by_cell.setdefault((r.cell_x, r.cell_y), []).append(
                    r.task_id)
        for (cx, cy), ids in by_cell.items():
            a = self.mp((cx + 0.5) * self.pitch, (cy + 0.5) * self.pitch)
            text(panel, ' '.join(sorted(ids)), (a[0] - 96, a[1] + 18),
                 0.45, (0, 0, 0), 1, bg=(120, 255, 160))

    def _legend(self, panel, lay=ALL_LAYERS, map_classes=None) -> None:
        y = LOW_H - 12
        x = 10
        items = []
        placed = 'dots' in lay or 'rays' in lay
        for name, col, prefix in (
                ('survivor', CLASS_COLOURS['survivor'], 'survivor'),
                ('QR', CLASS_COLOURS['qr_code'], 'qr'),
                ('curtain', CLASS_COLOURS['curtain'], 'curtain'),
                ('stairs', CLASS_COLOURS['stairs'], 'stairs'),
                ('terrain', CLASS_COLOURS['uneven_terrain'], 'uneven_terrain'),
                ('VLM item', VLM_COLOUR, 'vlm:'),
                ('VLM hazard', HAZARD_COLOUR, 'vlm:')):
            if placed and (not map_classes or any(
                    p.startswith(prefix) or prefix.startswith(p)
                    for p in map_classes)):
                items.append((name, col))
        if 'lidar' in lay:
            items.append(('lidar slice', (90, 255, 255)))
        if 'hints' in lay:
            items.append(('hint', (120, 220, 255)))
        if 'attention' in lay:
            items.append(('attention request', (90, 140, 255)))
        if 'reports' in lay:
            items.append(('task', (120, 255, 160)))
        for name, col in items:
            cv2.circle(panel, (x + 5, y - 5), 5, col, -1)
            x += 16 + text(panel, name, (x + 14, y), 0.42, GREY) + 14
        text(panel, 'top-down arena map', (10, 22), 0.55, (220, 220, 220))

    # --- feed
    def _feed(self, panel, t, seg=None) -> None:
        seg = seg or {}
        panel[:] = PANEL
        pw = panel.shape[1]
        parts = set(seg.get('feed', FEED_PARTS))
        notes = seg.get('notes', [])
        y = 10
        if notes:
            text(panel, 'in this section', (14, y + 24), 0.6,
                 (220, 220, 220), 2)
            y += 60
            for note in notes:
                for j, line in enumerate(wrap(note, 70)):
                    text(panel, ('- ' if j == 0 else '  ') + line,
                         (14, y), 0.52, (215, 215, 215))
                    y += 26
                y += 8
            y += 6
            if parts:
                cv2.line(panel, (10, y), (pw - 10, y), (70, 70, 78), 1)
                y += 6
        if 'cellmap' in parts:
            y = self._feed_cellmap(panel, t, y)
        if 'query' in parts:
            y = self._feed_query(panel, t, y)
        if 'events' in parts:
            self._feed_events(panel, t, y, seg.get('events'))

    def _feed_cellmap(self, panel, t, y0) -> int:
        """Draw the reporter's cell map; return the next free row."""
        pw = panel.shape[1]
        text(panel, 'cell map (VLM and detector evidence)', (14, y0 + 14),
             0.55, (220, 220, 220))
        maps = before(self.out.cell_maps, t)
        rows = []
        if maps:
            for mk in maps[-1][1].markers:
                if mk.ns == 'cells' and mk.text and \
                        not mk.text.startswith('?'):
                    rows.append((self.cell_of(mk.pose.position.x,
                                              mk.pose.position.y), mk.text))
        yy = y0 + 40
        if not rows:
            text(panel, 'no scene resolved yet', (14, yy), 0.48, GREY)
            yy += 24
        for cell, txt in sorted(rows):
            scene = txt.split()[0]
            items = txt[txt.find('[') + 1:txt.find(']')] if '[' in txt \
                else ''
            col = SCENE_COLOURS.get(scene, (220, 220, 220))
            text(panel, f'({cell[0]},{cell[1]})', (14, yy), 0.5, GREY)
            text(panel, scene.replace('_', ' '), (80, yy), 0.55, col, 2)
            text(panel, items.replace('_', ' ')[:58], (230, yy), 0.45,
                 (220, 220, 220))
            yy += 24
        yy = max(yy, y0 + 140) + 6
        cv2.line(panel, (10, yy), (pw - 10, yy), (70, 70, 78), 1)
        return yy

    def _feed_query(self, panel, t, y0) -> int:
        """Draw the latest cell query and its answer; return the next row."""
        pw = panel.shape[1]
        y = y0 + 24
        text(panel, 'latest VLM cell query', (14, y), 0.55, (220, 220, 220))
        reqs = before(self.out.requests, t)
        y += 12
        bottom = y + 40
        if reqs:
            rt, req = reqs[-1]
            mosaic = decode_compressed(bytes(req.image.data))
            th_h = 150
            th_w = int(mosaic.shape[1] * th_h / mosaic.shape[0])
            if th_w > 420:
                th_w, th_h = 420, int(mosaic.shape[0] * 420 / mosaic.shape[1])
            thumb = cv2.resize(mosaic, (th_w, th_h),
                               interpolation=cv2.INTER_AREA)
            panel[y:y + th_h, 14:14 + th_w] = thumb
            cv2.rectangle(panel, (14, y), (14 + th_w, y + th_h), VLM_COLOUR,
                          1)
            x = 14 + th_w + 16
            text(panel, f'cell ({req.cell_x},{req.cell_y})', (x, y + 18),
                 0.55, VLM_COLOUR, 2)
            text(panel, 'views: ' + ', '.join(req.cameras), (x + 150, y + 18),
                 0.45, GREY)
            res = self.result_by_req.get(req.request_id)
            ry = y + 44
            if res is None or res[0] > t:
                text(panel, 'waiting for the VLM...', (x, ry), 0.5,
                     (200, 200, 200))
                ry += 22
            else:
                r = res[1]
                items = list(r.object_labels) + list(r.hazard_labels)
                for k, v in (('scene', r.scene_type),
                             ('items', ', '.join(items) or '-'),
                             ('printed person', 'yes' if
                              r.printed_person_visible else 'no'),
                             ('confidence', f'{r.confidence:.2f}, '
                              f'{r.latency_s:.1f} s')):
                    text(panel, k, (x, ry), 0.45, GREY)
                    text(panel, v.replace('_', ' ')[:34], (x + 130, ry),
                         0.47, (255, 255, 255))
                    ry += 21
            bottom = max(y + th_h, ry) + 10
        else:
            text(panel, 'none yet', (14, y + 20), 0.5, GREY)
        cv2.line(panel, (10, bottom), (pw - 10, bottom), (70, 70, 78), 1)
        return bottom

    def _feed_events(self, panel, t, y0, kinds=None) -> None:
        """Draw the latest events, optionally of some kinds only."""
        y = y0 + 22
        text(panel, 'events', (14, y), 0.55, (220, 220, 220))
        evs = [e for e in self.events
               if e[0] <= t and (not kinds or e[1] in kinds)]
        n = max(1, (LOW_H - y - 16) // 21)
        yy = y + 24
        for et, kind, line, col in evs[-n:]:
            text(panel, f'{et - self.walk.start:6.1f}', (14, yy), 0.42,
                 GREY)
            text(panel, kind, (80, yy), 0.42, col, 1)
            text(panel, line[:84], (148, yy), 0.42, (230, 230, 230))
            yy += 21

    def _footer(self, img, t) -> None:
        y0 = H - FOOT_H
        cv2.rectangle(img, (0, y0), (W, H), (16, 16, 20), -1)
        latest = {}
        for _, r in before(self.out.reports, t):
            latest[r.task_id] = r
        ids = sorted(set(self.cfg.get('tasks', [])) | set(latest))
        x = 14
        text(img, 'tasks', (x, y0 + 29), 0.55, GREY)
        x += 70
        cw = (W - x - 14) // max(1, len(ids))
        for tid in ids:
            r = latest.get(tid)
            if r is None or r.status == 0:
                col, what, st = (60, 60, 66), '-', 'none'
            else:
                col = (60, 150, 70) if r.status in (2, 6) else (40, 120, 200)
                what = (r.label or r.scene_type or r.message or '')
                if r.task_type in ('object', 'hazard', 'survivor') and \
                        r.has_cell:
                    what += f' ({r.cell_x},{r.cell_y})'
                st = STATUS_NAMES.get(r.status, '?')
            cv2.rectangle(img, (x, y0 + 6), (x + cw - 10, H - 6), col, -1)
            text(img, f'{tid}  {what.replace("_", " ")[:30]}',
                 (x + 8, y0 + 22), 0.45, (255, 255, 255), 1)
            text(img, st, (x + 8, y0 + 38), 0.38, (230, 230, 230))
            x += cw

    # --- fusion explainer
    def _explain(self, low, t, seg) -> None:
        """Step-by-step view of one located detection."""
        low[:] = PANEL
        cam = seg.get('camera', 'front')
        steps = seg.get('steps', [])
        k = seg.get('_step', 0)
        d = self._pick_target(cam, t, seg)
        lw = min(int(LOW_H * 16 / 9), 1060)
        if k >= len(steps) - 1 and seg.get('map_last', True):
            sub = np.zeros((LOW_H, MAP_W, 3), np.uint8)
            self._map(sub, t, dict(seg, dot_s=0.0))
            low[:, :MAP_W] = sub
            lw = MAP_W
        else:
            mode = {0: 'none', 1: 'all'}.get(k, 'boxes')
            big = self.camera_panel(cam, t, {'points': mode, 'no_vlm': True},
                                    (lw, LOW_H), focus=d)
            low[:, :lw] = big
        x = lw + 24
        text(low, 'locating one detection', (x, 36), 0.75, (255, 255, 255),
             2)
        yy = 80
        for i, st in enumerate(steps):
            col = (255, 255, 255) if i <= k else (90, 90, 96)
            text(low, f'{i + 1}', (x, yy), 0.8, col, 2)
            lines = wrap(st, int((W - x - 60) / 10.5))
            for j, line in enumerate(lines):
                text(low, line, (x + 34, yy + j * 24), 0.55, col)
            yy += 24 * len(lines) + 22
        if d is not None and k >= len(steps) - 1:
            cell = self.cell_of(d.position.x, d.position.y)
            text(low, f'{d.class_name} at ({d.position.x:.2f}, '
                 f'{d.position.y:.2f}) m, {d.range_m:.2f} m away',
                 (x, yy + 10), 0.6, (120, 255, 160), 2)
            text(low, f'-> cell ({cell[0]},{cell[1]})', (x, yy + 42), 0.8,
                 (120, 255, 160), 2)
            if seg.get('truth_xy'):
                tx, ty = seg['truth_xy']
                err = math.hypot(d.position.x - tx, d.position.y - ty)
                text(low, f'measured on the arena floor: ({tx:.2f}, {ty:.2f})'
                     f' m, {err * 100:.0f} cm away', (x, yy + 80), 0.55,
                     (200, 200, 200))

    def _pick_target(self, cam, t, seg):
        best = None
        for lt, d in self.located_flat:
            if d.camera != cam or not d.has_position or not d.valid:
                continue
            if seg.get('class') and d.class_name != seg['class']:
                continue
            if best is None or abs(lt - t) < abs(best[0] - t):
                best = (lt, d)
        return best[1] if best else None


# ----------------------------------------------------------------- compare

class Compare:
    """Two models on the same camera frames, side by side."""

    def __init__(self, models: Sequence[str], score: float) -> None:
        """Load the models (dirs under the package's models/)."""
        from lite3_perception.core.detection import ClassMap, load_yaml
        from lite3_perception.core.openvino_model import (
            load_model_info, OpenVinoDetector)
        pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        classes = load_yaml(os.path.join(pkg, 'config', 'classes.yaml'))
        self.models = []
        for name in models:
            info = load_model_info(os.path.join(pkg, 'models', name))
            self.models.append((name, info, OpenVinoDetector(info, 'CPU', 4),
                                ClassMap.build(classes, 'auto', info.names)))
        self.score = score

    def run(self, img: np.ndarray, i: int):
        """Run model i on img; return its detections."""
        from lite3_perception.core.detection import postprocess, preprocess
        _, info, model, cmap = self.models[i]
        tensor, lb = preprocess(img, info.imgsz)
        return postprocess(model.infer(tensor), lb, cmap, self.score, 0.5, 50)


def compare_frame(r: Renderer, cmp: Compare, t: float, seg: dict,
                  ) -> np.ndarray:
    """Frame of a compare segment: one camera, model A | model B."""
    img = np.full((H, W, 3), BG, np.uint8)
    r._bar(img, t, seg)
    cam = seg.get('camera', 'front')
    _, src = r.image(cam)
    pw = (W - 36) // 2
    ph = int(pw * (src.shape[0] / src.shape[1])) if src is not None else 600
    ph = min(ph, H - BAR_H - 70)
    pw2 = int(ph * src.shape[1] / src.shape[0]) if src is not None else pw
    x0 = (W - 2 * pw2 - 12) // 2
    for i, label in enumerate(seg.get('labels', ['A', 'B'])):
        x = x0 + i * (pw2 + 12)
        y = BAR_H + 40
        text(img, label, (x, y - 10), 0.7, (255, 255, 255), 2)
        if src is None:
            continue
        dets = cmp.run(src, i)
        panel = cv2.resize(src, (pw2, ph), interpolation=cv2.INTER_AREA)
        sx, sy = pw2 / src.shape[1], ph / src.shape[0]
        for d in dets:
            c = CLASS_COLOURS.get(d.class_name, (200, 200, 200))
            p1 = (int(d.x1 * sx), int(d.y1 * sy))
            p2 = (int(d.x2 * sx), int(d.y2 * sy))
            cv2.rectangle(panel, p1, p2, c, 2, cv2.LINE_AA)
            text(panel, f'{d.class_name} {d.score:.2f}',
                 (p1[0] + 2, p1[1] - 4), 0.5, (0, 0, 0), 1, bg=c)
        img[y:y + ph, x:x + pw2] = panel
    return img


# ----------------------------------------------------------------- cards

def card(lines: Sequence[dict], seg: dict) -> np.ndarray:
    """Draw a title card from lines of {text, size, colour?}."""
    img = np.full((H, W, 3), (14, 14, 18), np.uint8)
    total = sum(int(52 * ln.get('size', 1.0)) + 14 for ln in lines)
    y = 220 if seg.get('diagram') else (H - total) // 2 + 40
    for ln in lines:
        size = ln.get('size', 1.0)
        thick = 2 if size >= 1.0 else 1
        s = ln.get('text', '')
        (w, h), _ = cv2.getTextSize(s, FONT, size, thick)
        col = tuple(ln.get('colour', (240, 240, 240)))
        cv2.putText(img, s, ((W - w) // 2, y), FONT, size, col, thick,
                    cv2.LINE_AA)
        y += int(52 * size) + 14
    if seg.get('diagram'):
        draw_diagram(img)
    return img


def draw_diagram(img) -> None:
    """Draw the perception pipeline as boxes and arrows (title card)."""
    boxes = {
        'cameras': (100, 560, 'cameras x3'),
        'det': (430, 500, 'detector (YOLO11n)'),
        'qr': (430, 620, 'QR reader'),
        'lidar': (430, 780, 'lidar + TF (SLAM pose)'),
        'fus': (770, 640, 'lidar fusion'),
        'vlm': (770, 880, 'scene query -> VLM'),
        'rep': (1110, 640, 'reporter (cell map)'),
        'score': (1480, 560, 'scoring client'),
        'nav': (1480, 720, 'mission_nav'),
    }
    bw, bh = 260, 64
    for _, (x, y, s) in boxes.items():
        cv2.rectangle(img, (x, y), (x + bw, y + bh), (90, 90, 100), 2)
        (w, _), _ = cv2.getTextSize(s, FONT, 0.6, 1)
        cv2.putText(img, s, (x + (bw - w) // 2, y + 40), FONT, 0.6,
                    (230, 230, 230), 1, cv2.LINE_AA)

    def port(name, side):
        x, y, _ = boxes[name]
        return {'l': (x, y + bh // 2), 'r': (x + bw, y + bh // 2),
                't': (x + bw // 2, y), 'b': (x + bw // 2, y + bh)}[side]

    def arrow(a, sa, b, sb, label='', shift=(0, 0)):
        p, q = port(a, sa), port(b, sb)
        p = (p[0] + shift[0], p[1] + shift[1])
        q = (q[0] + shift[0], q[1] + shift[1])
        cv2.arrowedLine(img, p, q, (150, 200, 255), 2, cv2.LINE_AA,
                        tipLength=12 / max(1.0, math.hypot(q[0] - p[0],
                                                           q[1] - p[1])))
        if label:
            cv2.putText(img, label, ((p[0] + q[0]) // 2 + 8,
                                     (p[1] + q[1]) // 2 - 10), FONT, 0.5,
                        (150, 200, 255), 1, cv2.LINE_AA)

    arrow('cameras', 'r', 'det', 'l')
    arrow('cameras', 'r', 'qr', 'l')
    arrow('det', 'r', 'fus', 'l', 'boxes')
    arrow('lidar', 'r', 'fus', 'l')
    arrow('fus', 'r', 'rep', 'l', 'located')
    # QR text goes over the fusion box to the reporter.
    a, b = port('qr', 'r'), port('rep', 't')
    pts = [a, (a[0] + 30, a[1]), (a[0] + 30, 600), (b[0], 600)]
    for p, q in zip(pts, pts[1:]):
        cv2.line(img, p, q, (150, 200, 255), 2, cv2.LINE_AA)
    cv2.arrowedLine(img, pts[-1], b, (150, 200, 255), 2, cv2.LINE_AA,
                    tipLength=0.3)
    cv2.putText(img, 'decoded text', (a[0] + 300, 590), FONT, 0.5,
                (150, 200, 255), 1, cv2.LINE_AA)
    arrow('rep', 'b', 'vlm', 'r', 'cell views', (-30, 0))
    arrow('vlm', 't', 'fus', 'b', 'VLM boxes')
    arrow('rep', 'r', 'score', 'l', 'M01-M05')
    arrow('rep', 'r', 'nav', 'l', 'hints, attention')


# ----------------------------------------------------------------- main

def main() -> int:
    """Render the segments to one H.264 video."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--bag', required=True)
    ap.add_argument('--outputs', required=True)
    ap.add_argument('--truth', required=True)
    ap.add_argument('--edl', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--only', type=int, default=-1,
                    help='render only segment N (for previews)')
    ap.add_argument('--still', type=float, default=-1.0,
                    help='write one PNG at this bag second and stop')
    ap.add_argument('--previews', default='',
                    help='write one PNG per segment to this folder instead')
    args = ap.parse_args()

    with open(args.edl, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    fps = float(cfg.get('fps', 15))
    walk = Walk(args.bag, args.truth, float(cfg.get('cell_pitch_m', 1.02)))
    out = read_outputs(args.outputs)
    r = Renderer(walk, out, cfg)
    cmp = None

    if args.still >= 0:
        t = walk.start + args.still
        walk.seek(t)
        walk.advance(t)
        cv2.imwrite(args.out, r.frame(t, {'chapter': 'still'}))
        return 0

    if args.previews:
        os.makedirs(args.previews, exist_ok=True)
        for i, seg in enumerate(cfg['segments']):
            if args.only >= 0 and i != args.only:
                continue
            kind = seg.get('type', 'play')
            path = os.path.join(args.previews, f'seg_{i:02d}_{kind}.png')
            if kind == 'card':
                cv2.imwrite(path, card(seg.get('lines', []), seg))
                continue
            a = float(seg.get('start', seg.get('at', 0.0)))
            b = float(seg.get('end', a))
            t = walk.start + (a + b) / 2
            walk.seek(t)
            walk.advance(t)
            if kind == 'compare':
                if cmp is None:
                    cmp = Compare(cfg['compare_models'],
                                  float(cfg.get('score', 0.35)))
                img = compare_frame(r, cmp, t, seg)
            elif kind == 'freeze':
                steps = seg.get('steps', []) or [None]
                for k in range(len(steps)):
                    cv2.imwrite(path.replace('.png', f'_{k}.png'),
                                r.frame(t, dict(seg, _step=k)))
                continue
            else:
                img = r.frame(t, seg)
            cv2.imwrite(path, img)
        return 0

    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*'avc1'), fps,
                             (W, H))
    n = 0
    for i, seg in enumerate(cfg['segments']):
        if args.only >= 0 and i != args.only:
            continue
        kind = seg.get('type', 'play')
        print(f'segment {i}: {kind} {seg.get("chapter", "")}', flush=True)
        if kind == 'card':
            img = card(seg.get('lines', []), seg)
            for _ in range(int(seg.get('seconds', 3) * fps)):
                writer.write(img)
                n += 1
            continue
        start = walk.start + float(seg.get('start', seg.get('at', 0.0)))
        walk.seek(start)
        if kind == 'freeze':
            walk.advance(start)
            steps = seg.get('steps', [])
            per = float(seg.get('seconds', 4)) / max(1, len(steps) or 1)
            for k in range(max(1, len(steps))):
                s = dict(seg, _step=k)
                img = r.frame(start, s)
                for _ in range(int(per * fps)):
                    writer.write(img)
                    n += 1
            continue
        end = walk.start + float(seg.get('end', walk.duration))
        speed = float(seg.get('speed', 1.0))
        if kind == 'compare' and cmp is None:
            cmp = Compare(cfg['compare_models'], float(cfg.get('score', 0.35)))
        t = start
        while t <= end:
            walk.advance(t)
            img = compare_frame(r, cmp, t, seg) if kind == 'compare' else \
                r.frame(t, seg)
            writer.write(img)
            n += 1
            t += speed / fps
    writer.release()
    print(f'wrote {n} frames ({n / fps:.0f} s) to {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
