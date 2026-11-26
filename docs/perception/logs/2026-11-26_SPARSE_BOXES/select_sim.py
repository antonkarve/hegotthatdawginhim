"""Selective scene boxes: wall-backed cells viewed head-on (methods 1 and 2)."""
import math, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import CompressedImage

from sim import WALKS, frames, score
import scene_boxes as tool
from lite3_perception.core.projection import make_transform
from lite3_perception.core.tf_tree import StaticTree

PITCH = 1.02
MOUNT = {'front': 0.0, 'left': math.pi / 2, 'right': -math.pi / 2}
SIDES = {'-x': (-1, 0), '+x': (1, 0), '-y': (0, -1), '+y': (0, 1)}


def walk_data(w):
    """Frame poses (t, cam) -> (x, y, yaw) in arena; final map; arena inverse."""
    src, bag, truth_path = WALKS[w]
    comp, truth, _ = tool._setup(type('A', (), {'truth': truth_path})())
    inv = np.linalg.inv(truth.arena)
    want = frames(src)
    info = rosbag2_py.Info().read_metadata(bag, '')
    present = {t.topic_metadata.name for t in info.topics_with_message_count}
    topic_cam = {next(t for t in c if t in present): cam
                 for cam, c in tool.CAMERA_TOPICS.items()}
    # header-relative t base: as in sim.frames (median offset of side cams)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=info.storage_identifier),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topic_cam) + ['/tf', '/tf_static', '/map']))
    import json, statistics
    rows = [json.loads(l) for l in open(os.path.join(src, 'replies.jsonl'))]
    rows = [x for x in rows if x['kind'] == 'box']
    start = statistics.median(x['sec'] + x['nanosec'] * 1e-9 - x['t']
                              for x in rows if x['camera'] != 'front')
    by_cam = {}
    for t, c in want:
        by_cam.setdefault(c, []).append(t)
    tree, poses, last_map = StaticTree(), {}, None
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/map':
            last_map = data
            continue
        if topic in ('/tf', '/tf_static'):
            for tf in deserialize_message(data, TFMessage).transforms:
                tr, q = tf.transform.translation, tf.transform.rotation
                tree.add(tf.header.frame_id, tf.child_frame_id,
                         make_transform([tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w]))
            continue
        cam = topic_cam[topic]
        msg = deserialize_message(data, CompressedImage)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - start
        ts = by_cam.get(cam, [])
        near = min(ts, key=lambda x: abs(x - t), default=None)
        if near is None or abs(near - t) > 0.05 or (near, cam) in poses:
            continue
        if 'map' not in tree.frames() or 'base_link' not in tree.frames():
            continue
        p = tree.lookup('map', 'base_link')
        if p is None:
            continue
        p = inv @ p
        poses[(near, cam)] = (p[0, 3], p[1, 3], math.atan2(p[1, 0], p[0, 0]))
    m = deserialize_message(last_map, OccupancyGrid)
    return poses, m, truth


class Walls:
    def __init__(self, m, truth):
        self.res, self.ox, self.oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        self.W, self.H = m.info.width, m.info.height
        self.g = np.array(m.data, np.int16).reshape(self.H, self.W)
        self.A = truth.arena                        # arena -> map

    def val(self, x, y):
        p = self.A @ np.array([x, y, 0.0, 1.0])
        i, j = int((p[0] - self.ox) / self.res), int((p[1] - self.oy) / self.res)
        return self.g[j, i] if 0 <= i < self.W and 0 <= j < self.H else -1

    def edge(self, x0, y0, x1, y1):
        n, band = 12, 0.10
        nx, ny = (y1 - y0), -(x1 - x0); L = math.hypot(nx, ny); nx, ny = nx / L, ny / L
        occ = 0
        for k in range(n):
            t = 0.15 + 0.7 * k / (n - 1)
            px, py = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
            if max(self.val(px + nx * o, py + ny * o) for o in np.linspace(-band, band, 5)) >= 50:
                occ += 1
        return occ >= 0.4 * n

    def cell_walls(self, cx, cy):
        x, y, h = cx * PITCH, cy * PITCH, PITCH / 2
        return {'-x': self.edge(x - h, y - h, x - h, y + h), '+x': self.edge(x + h, y - h, x + h, y + h),
                '-y': self.edge(x - h, y - h, x + h, y - h), '+y': self.edge(x - h, y + h, x + h, y + h)}

    def blocked(self, x0, y0, x1, y1):
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.05))
        return any(self.val(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) >= 50
                   for k in range(1, n - 1))


def candidates(walls, mode):
    out = {}
    for cx in range(-1, 7):
        for cy in range(-2, 7):
            if walls.val(cx * PITCH, cy * PITCH) < 0:
                continue
            e = walls.cell_walls(cx, cy)
            n = sum(e.values())
            corner = n == 2 and not ((e['-x'] and e['+x']) or (e['-y'] and e['+y']))
            if n == 3 or (mode == 'walls2' and corner):
                out[(cx, cy)] = [s for s, v in e.items() if not v]
    return out


def qualifies(pose, cam, cell, open_sides, walls):
    x, y, yaw = pose
    a = yaw + MOUNT[cam]
    cx, cy = cell[0] * PITCH, cell[1] * PITCH
    dx, dy = cx - x, cy - y
    d = math.hypot(dx, dy)
    if round(x / PITCH) == cell[0] and round(y / PITCH) == cell[1]:
        return None
    if not 0.7 <= d <= 3.2:
        return None
    aim = abs((math.atan2(dy, dx) - a + math.pi) % (2 * math.pi) - math.pi)
    if aim > math.radians(25):
        return None
    best = None
    for s in open_sides:
        ox, oy = SIDES[s]
        inward = math.atan2(-oy, -ox)            # looking into the cell from that side
        head = abs((math.atan2(dy, dx) - inward + math.pi) % (2 * math.pi) - math.pi)
        mx, my = cx + ox * PITCH / 2, cy + oy * PITCH / 2
        if head <= math.radians(35) and not walls.blocked(x, y, mx, my):
            best = head if best is None else min(best, head)
    return None if best is None else aim + best


def select(poses, walls, mode, gap=8.0, per_cell=2, cell_gap=4.0):
    keep, last, used = [], -1e9, {}
    cands = candidates(walls, mode) if mode != 'axis' else {}
    for (t, cam) in sorted(poses):
        if t - last < gap:
            continue
        pose = poses[(t, cam)]
        if mode == 'axis':
            a = (pose[2] + MOUNT[cam]) % (math.pi / 2)
            if min(a, math.pi / 2 - a) <= math.radians(10):
                keep.append((t, cam)); last = t
            continue
        hits = []
        for cell, sides in cands.items():
            if len(used.get(cell, [])) >= per_cell or any(t - u < cell_gap for u in used.get(cell, [])):
                continue
            q = qualifies(pose, cam, cell, sides, walls)
            if q is not None:
                hits.append((q, cell))
        if hits:
            _, cell = min(hits)
            used.setdefault(cell, []).append(t)
            keep.append((t, cam)); last = t
    return keep, cands, used


if __name__ == '__main__':
    for w in WALKS:
        poses, m, truth = walk_data(w)
        walls = Walls(m, truth)
        print(f'{w}: {len(poses)} frames with a pose')
        for mode in ('walls3', 'walls2', 'axis'):
            keep, cands, used = select(poses, walls, mode)
            res = {mf: score(w, keep, mf) for mf in (1, 2)}
            print(f'  {mode:6s}: {len(keep):3d} queries; candidates {sorted(cands)}; '
                  f'queried {sorted(used)}')
            for mf, r in res.items():
                print(f'      min_frames {mf}: right/wrong/missing {r[0]}/{r[1]}/{r[2]}; false cells {r[3]}')
