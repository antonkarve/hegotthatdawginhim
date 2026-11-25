"""
Replay a walk bag through perception and record /perception/located.

Shared by the bag gate tests (test_bag_cells.py, test_bag_people.py) and
tools/replay_bag.py. Starts perception_bag.launch.py with the bag's side
cameras (compressed, /bag/... throttled topics when present), plays the bag
with --clock, and records every LocatedDetection as a core/bag_eval Record.

The bag's /tf_static is remapped and relayed by this process, so the
truth.yaml arena (re-derived from the start stop) replaces the recorded
map -> arena, and a walk's own side-camera mounts (an extrinsics.yaml,
mount_statics()) can replace the recorded ones. LITE3_DETECTOR_MODEL
(a model dir under models/) replaces the detector's model. Records are cached as JSON
lines: a second test on the same bag and code reads the cache instead of
replaying again.
"""

import json
import os
import signal
import subprocess
import tempfile
import time
from typing import List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import rosbag2_py
from tf2_msgs.msg import TFMessage
import yaml

from lite3_interfaces.msg import Hint
from lite3_perception.contract_qos import HINTS
from lite3_perception.core.bag_eval import HintRecord, QrRecord, Record
from lite3_perception.core.projection import matrix_quaternion
from lite3_perception.internal_qos import INTERNAL
from lite3_perception_interfaces.msg import LocatedDetectionArray, QrDecode

SHARE = get_package_share_directory('lite3_perception')
READY_TIMEOUT_S = 90.0
DRAIN_S = 3.0
STATIC_QOS = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
BAG_STATIC = '/bag_tf_static'
HINT_KINDS = {Hint.KIND_CURTAIN: 'curtain', Hint.KIND_STAIRS: 'stairs',
              Hint.KIND_UNEVEN_TERRAIN: 'uneven_terrain'}
# Proposed kinds (PLAN_P8b task 1), once Hint.msg has them.
for _const, _name in (('KIND_SLOTS', 'slots'),
                      ('KIND_FINAL_BOUNDARY', 'final_tape')):
    if hasattr(Hint, _const):
        HINT_KINDS[getattr(Hint, _const)] = _name


def mount_statics(path: str) -> dict:
    """{child frame: TransformStamped} for the side-camera mounts in path."""
    from lite3_perception.core.extrinsics import load, static_frames
    out = {}
    if not path:
        return out
    parent, mounts = load(path)
    for f in static_frames(parent, mounts):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = f.parent, f.child
        (tf.transform.translation.x, tf.transform.translation.y,
         tf.transform.translation.z) = f.translation
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = f.quaternion
        out[f.child] = tf
    return out


def walk_extrinsics(truth_path: str) -> str:
    """
    Return the side-camera mounts file for a walk.

    LITE3_EXTRINSICS, else extrinsics.yaml next to its truth.yaml, else ''
    (the bag's recorded mounts).
    """
    path = os.environ.get('LITE3_EXTRINSICS', '')
    if path:
        return path
    near = os.path.join(os.path.dirname(os.path.abspath(truth_path)),
                        'extrinsics.yaml') if truth_path else ''
    return near if near and os.path.isfile(near) else ''


def bag_topics(bag: str) -> dict:
    """Message count per topic."""
    info = rosbag2_py.Info().read_metadata(bag, '')
    return {t.topic_metadata.name: t.message_count
            for t in info.topics_with_message_count}


def bag_cameras_yaml(bag: str, out_path: str) -> str:
    """Write a cameras.yaml for the bag: side cameras compressed."""
    with open(os.path.join(SHARE, 'config', 'cameras.yaml'), 'r') as f:
        data = yaml.safe_load(f)
    cams = data['/**']['ros__parameters']['cameras']
    topics = bag_topics(bag)
    for name in ('left', 'right'):
        for base in (f'/bag/cam_{name}/image_raw', f'/cam_{name}/image_raw'):
            if topics.get(base + '/compressed'):
                cams[name]['image_topic'] = base
                cams[name]['transport'] = 'compressed'
                break
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out_path


def _stop(proc, timeout=15.0):
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def _record(d, bag_start: float) -> Record:
    s = d.header.stamp
    p, c = d.position, d.camera_position
    b = d.bbox
    return Record(
        t=s.sec + s.nanosec * 1e-9 - bag_start, camera=d.camera,
        class_name=d.class_name,
        box=(b.center.position.x, b.center.position.y, b.size_x, b.size_y),
        has_position=d.has_position, position=(p.x, p.y, p.z),
        camera_position=(c.x, c.y, c.z), range_m=float(d.range_m),
        valid=d.valid, reject_reason=d.reject_reason,
        top_height_m=float(d.top_height_m), score=float(d.score),
        floor=((d.floor_position.x, d.floor_position.y, 0.0)
               if d.has_floor_position else None),
        floor_yaw=float(d.floor_yaw))


def save_records(path: str, records: List[Record],
                 qr: Optional[List[QrRecord]] = None,
                 hints: Optional[List[HintRecord]] = None) -> None:
    """Write located, QR and hint records as JSON lines, tagged by kind."""
    with open(path, 'w') as f:
        for r in records:
            f.write(json.dumps({'kind': 'located', **r.__dict__}) + '\n')
        for q in qr or []:
            f.write(json.dumps({'kind': 'qr', **q.__dict__}) + '\n')
        for h in hints or []:
            d = dict(h.__dict__)
            d['hint_kind'] = d.pop('kind')       # 'kind' tags the record
            f.write(json.dumps({'kind': 'hint', **d}) + '\n')


def _is_hint(d: dict) -> bool:
    # Caches written before 2026-11-24 13:00 lost the 'hint' tag to the
    # hint's own kind; their hint lines are the ones with a hint_id.
    return d.get('kind') == 'hint' or 'hint_id' in d


def load_hints(path: str) -> List[HintRecord]:
    """Read the hint records of a replay cache (none in older caches)."""
    out = []
    with open(path) as f:
        for line in f:
            d = json.loads(line)
            if _is_hint(d):
                kind = d.pop('hint_kind', None) or d.pop('kind')
                d.pop('kind', None)
                d['near'], d['far'] = tuple(d['near']), tuple(d['far'])
                out.append(HintRecord(kind=kind, **d))
    return out


def load_replay(path: str) -> Tuple[List[Record], List[QrRecord]]:
    """Read records written by save_records (untagged lines are located)."""
    located, qr = [], []
    with open(path) as f:
        for line in f:
            d = json.loads(line)
            if _is_hint(d):
                continue
            kind = d.pop('kind', 'located')
            if kind == 'qr':
                d['box'] = tuple(d['box'])
                qr.append(QrRecord(**d))
                continue
            for k in ('box', 'position', 'camera_position'):
                d[k] = tuple(d[k])
            if d.get('floor') is not None:
                d['floor'] = tuple(d['floor'])
            located.append(Record(**d))
    return located, qr


def load_records(path: str) -> List[Record]:
    """Read the located records written by save_records."""
    return load_replay(path)[0]


def replay_bag(bag: str, arena: Optional[np.ndarray], log=print,
               launch_log: str = '', extrinsics: str = '',
               hints: Optional[List[HintRecord]] = None
               ) -> Tuple[List[Record], List[QrRecord]]:
    """
    Play the bag through perception; return located detections and decodes.

    arena: map -> arena (4 x 4) replacing the bag's, or None to keep it.
    Times are bag seconds from the start of the recording, as truth.yaml.
    launch_log: file for the launch output (node logs, stats lines).
    extrinsics: side-camera mounts replacing the bag's ('' keeps them).
    hints: if given, the reporter's /perception/hints are appended to it.
    """
    info = rosbag2_py.Info().read_metadata(bag, '')
    bag_start = info.starting_time.nanoseconds / 1e9
    tmp = tempfile.mkdtemp(prefix='lite3_replay_')
    cameras = bag_cameras_yaml(bag, os.path.join(tmp, 'cameras.yaml'))
    if launch_log:
        os.makedirs(os.path.dirname(launch_log) or '.', exist_ok=True)
    out = open(launch_log, 'w') if launch_log else subprocess.DEVNULL
    launch_args = ['ros2', 'launch', 'lite3_perception',
                   'perception_bag.launch.py', f'cameras_path:={cameras}']
    if os.environ.get('LITE3_DETECTOR_MODEL'):
        launch_args.append(
            f'detector_model:={os.environ["LITE3_DETECTOR_MODEL"]}')
    launch = subprocess.Popen(
        launch_args,
        start_new_session=True, stdout=out, stderr=subprocess.STDOUT)
    play = None
    rclpy.init()
    node = rclpy.create_node('lite3_replay_probe')
    records: List[Record] = []
    qr: List[QrRecord] = []
    mounts = mount_statics(extrinsics)
    statics = dict(mounts)
    if mounts:
        log(f'side-camera mounts from {extrinsics}')
    static_pub = node.create_publisher(TFMessage, '/tf_static', STATIC_QOS)

    def publish_statics():
        static_pub.publish(TFMessage(transforms=list(statics.values())))

    def on_static(msg):
        for tf in msg.transforms:
            if arena is not None and tf.child_frame_id == 'arena':
                continue
            if tf.child_frame_id in mounts:
                continue
            statics[tf.child_frame_id] = tf
        publish_statics()

    def on_located(msg):
        records.extend(_record(d, bag_start) for d in msg.detections)

    def on_hint(msg):
        if hints is None:
            return
        s = msg.header.stamp
        hints.append(HintRecord(
            t=s.sec + s.nanosec * 1e-9 - bag_start, hint_id=msg.hint_id,
            kind=HINT_KINDS.get(msg.kind, 'unknown'),
            near=(msg.near_cell_x, msg.near_cell_y),
            far=(msg.far_cell_x, msg.far_cell_y),
            confidence=float(msg.confidence)))

    def on_qr(msg):
        s = msg.header.stamp
        b = msg.bbox
        qr.append(QrRecord(
            t=s.sec + s.nanosec * 1e-9 - bag_start, camera=msg.camera,
            text=msg.text, box=(b.center.position.x, b.center.position.y,
                                b.size_x, b.size_y)))

    try:
        if arena is not None:
            tf = TransformStamped()
            tf.header.frame_id = 'map'
            tf.child_frame_id = 'arena'
            (tf.transform.translation.x, tf.transform.translation.y,
             tf.transform.translation.z) = (float(v) for v in arena[:3, 3])
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = \
                matrix_quaternion(arena[:3, :3])
            statics['arena'] = tf
            publish_statics()
        node.create_subscription(TFMessage, BAG_STATIC, on_static, STATIC_QOS)
        node.create_subscription(LocatedDetectionArray, '/perception/located',
                                 on_located, INTERNAL)
        node.create_subscription(QrDecode, '/perception/qr', on_qr, INTERNAL)
        node.create_subscription(Hint, '/perception/hints', on_hint, HINTS)
        deadline = time.monotonic() + READY_TIMEOUT_S
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.count_publishers('/perception/located') >= 1:
                break
        else:
            raise RuntimeError('lidar_fusion did not start')
        time.sleep(5.0)          # detector model load
        if launch.poll() is not None:
            raise RuntimeError('perception launch exited')
        log(f'playing {bag} ({info.duration.nanoseconds / 1e9:.0f} s)')
        play = subprocess.Popen(
            ['ros2', 'bag', 'play', bag, '--clock', '--remap',
             f'/tf_static:={BAG_STATIC}'],
            start_new_session=True, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        while play.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
        end = time.monotonic() + DRAIN_S
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        _stop(play)
        _stop(launch)
        if launch_log:
            out.close()
        node.destroy_node()
        rclpy.shutdown()
    records.sort(key=lambda r: r.t)
    qr.sort(key=lambda r: r.t)
    return records, qr


def replay_located(bag: str, arena: Optional[np.ndarray],
                   log=print) -> List[Record]:
    """Play the bag through perception; return its located detections."""
    return replay_bag(bag, arena, log)[0]


def cached_replay(bag: str, arena: Optional[np.ndarray], cache: str,
                  log=print, extrinsics: str = '') -> Tuple[List[Record], List[QrRecord]]:
    """
    replay_bag, cached in the file cache (reused if it exists).

    The launch output goes next to the cache as <cache>.launch.log.
    """
    if cache and os.path.isfile(cache):
        log(f'using cached replay {cache}')
        return load_replay(cache)
    hints: List[HintRecord] = []
    records, qr = replay_bag(bag, arena, log,
                             cache + '.launch.log' if cache else '',
                             extrinsics, hints)
    if cache:
        save_records(cache, records, qr, hints)
    return records, qr
