"""
Replay a walk bag through perception and record /perception/located.

Shared by the bag gate tests (test_bag_cells.py, test_bag_people.py) and
tools/replay_bag.py. Starts perception_bag.launch.py with the bag's side
cameras (compressed, /bag/... throttled topics when present), plays the bag
with --clock, and records every LocatedDetection as a core/bag_eval Record.

The bag's /tf_static is remapped and relayed by this process, so the
truth.yaml arena (re-derived from the start stop) replaces the recorded
map -> arena. Records are cached as JSON lines: a second test on the same
bag and code reads the cache instead of replaying again.
"""

import json
import os
import signal
import subprocess
import tempfile
import time
from typing import List, Optional

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import rosbag2_py
from tf2_msgs.msg import TFMessage
import yaml

from lite3_perception.core.bag_eval import Record
from lite3_perception.core.projection import matrix_quaternion
from lite3_perception.internal_qos import INTERNAL
from lite3_perception_interfaces.msg import LocatedDetectionArray

SHARE = get_package_share_directory('lite3_perception')
READY_TIMEOUT_S = 90.0
DRAIN_S = 3.0
STATIC_QOS = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
BAG_STATIC = '/bag_tf_static'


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
        top_height_m=float(d.top_height_m))


def save_records(path: str, records: List[Record]) -> None:
    """Write records as JSON lines."""
    with open(path, 'w') as f:
        for r in records:
            f.write(json.dumps(r.__dict__) + '\n')


def load_records(path: str) -> List[Record]:
    """Read records written by save_records."""
    out = []
    with open(path) as f:
        for line in f:
            d = json.loads(line)
            for k in ('box', 'position', 'camera_position'):
                d[k] = tuple(d[k])
            out.append(Record(**d))
    return out


def replay_located(bag: str, arena: Optional[np.ndarray],
                   log=print) -> List[Record]:
    """
    Play the bag through perception; return its located detections.

    arena: map -> arena (4 x 4) replacing the bag's, or None to keep it.
    Times are bag seconds from the start of the recording, as truth.yaml.
    """
    info = rosbag2_py.Info().read_metadata(bag, '')
    bag_start = info.starting_time.nanoseconds / 1e9
    tmp = tempfile.mkdtemp(prefix='lite3_replay_')
    cameras = bag_cameras_yaml(bag, os.path.join(tmp, 'cameras.yaml'))
    launch = subprocess.Popen(
        ['ros2', 'launch', 'lite3_perception', 'perception_bag.launch.py',
         f'cameras_path:={cameras}'],
        start_new_session=True, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL)
    play = None
    rclpy.init()
    node = rclpy.create_node('lite3_replay_probe')
    records: List[Record] = []
    statics = {}
    static_pub = node.create_publisher(TFMessage, '/tf_static', STATIC_QOS)

    def publish_statics():
        static_pub.publish(TFMessage(transforms=list(statics.values())))

    def on_static(msg):
        for tf in msg.transforms:
            if arena is not None and tf.child_frame_id == 'arena':
                continue
            statics[tf.child_frame_id] = tf
        publish_statics()

    def on_located(msg):
        records.extend(_record(d, bag_start) for d in msg.detections)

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
        node.destroy_node()
        rclpy.shutdown()
    records.sort(key=lambda r: r.t)
    return records


def cached_replay(bag: str, arena: Optional[np.ndarray], cache: str,
                  log=print) -> List[Record]:
    """replay_located, cached in the file cache (reused if it exists)."""
    if cache and os.path.isfile(cache):
        log(f'using cached replay {cache}')
        return load_records(cache)
    records = replay_located(bag, arena, log)
    if cache:
        save_records(cache, records)
    return records
