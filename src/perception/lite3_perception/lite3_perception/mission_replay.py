"""
Mission replay of a walk bag through all perception nodes (P6 R5).

Plays the bag into perception_bag.launch.py with the replay VLM backend
(a reply file from tools/vlm_eval.py) and dry_run scoring, relays
/tf_static with the truth.yaml arena, injects /mission/state by bag time
from the truth stops that carry a mission_state, sends FINISHING at the
end (or at stop_at_s, when the bag's poses stop being valid), and records
scene requests and task submissions with their bag times.
"""

import os
import subprocess
import tempfile
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from geometry_msgs.msg import TransformStamped
from lite3_interfaces.msg import MissionState
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
import rosbag2_py
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from lite3_perception.contract_qos import MISSION_STATE
from lite3_perception.core.projection import matrix_quaternion
from lite3_perception.internal_qos import INTERNAL, TASKS
from lite3_perception.replay import (
    _stop, bag_cameras_yaml, BAG_STATIC, mount_statics, READY_TIMEOUT_S,
    STATIC_QOS)
from lite3_perception_interfaces.msg import SceneRequest, TaskSubmission

STATES = {
    'ON_STAIRS': MissionState.STATE_ON_STAIRS,
    'ON_TERRAIN': MissionState.STATE_ON_TERRAIN,
    'PUSHING_CURTAIN': MissionState.STATE_PUSHING_CURTAIN,
}


@dataclass
class MissionRecord:
    """What the replay produced."""

    requests: List[Tuple[float, Tuple[int, int], int]] = field(
        default_factory=list)                 # (bag s, cell, request id)
    submissions: List[Tuple[float, dict]] = field(default_factory=list)
    states: List[Tuple[float, str]] = field(default_factory=list)
    scenes: Dict[Tuple[int, int], str] = field(default_factory=dict)
    end_s: float = 0.0


def mission_replay(bag: str, arena: Optional[np.ndarray], reply_file: str,
                   state_windows: Sequence[Tuple[float, float, str]] = (),
                   stop_at_s: float = 0.0, log=print, launch_log: str = '',
                   pitch: float = 1.02, vlm_mode: str = 'replay',
                   competition_path: str = '',
                   extrinsics: str = '', record_path: str = '',
                   perception_path: str = '') -> MissionRecord:
    """
    Run the replay; return the record (times in bag seconds).

    state_windows: (start, end, ON_STAIRS | ON_TERRAIN | PUSHING_CURTAIN);
    EXPLORING outside them. stop_at_s: stop the bag there (0: play it all).
    vlm_mode 'live' queries the real backends with the reporter's own
    mosaics (development only: it spends cloud credit); reply_file is then
    unused. competition_path: a competition.yaml with this bag's own tasks
    (default: the installed one). extrinsics: side-camera mounts replacing
    the bag's ('' keeps them). record_path (live mode): file the VLM
    replies are appended to, a replay file for later runs. perception_path:
    a perception.yaml replacing the installed one ('' keeps it).
    """
    info = rosbag2_py.Info().read_metadata(bag, '')
    bag_start = info.starting_time.nanoseconds / 1e9
    tmp = tempfile.mkdtemp(prefix='lite3_mission_')
    cameras = bag_cameras_yaml(bag, os.path.join(tmp, 'cameras.yaml'))
    if launch_log:
        os.makedirs(os.path.dirname(launch_log) or '.', exist_ok=True)
    out = open(launch_log, 'w') if launch_log else subprocess.DEVNULL
    args = ['ros2', 'launch', 'lite3_perception', 'perception_bag.launch.py',
            f'cameras_path:={cameras}', f'vlm_mode:={vlm_mode}',
            'dry_run:=true']
    if reply_file:
        args.append(f'vlm_replay_path:={reply_file}')
    if competition_path:
        args.append(f'competition_path:={competition_path}')
    if record_path:
        args.append(f'vlm_record_path:={record_path}')
    if perception_path:
        args.append(f'perception_path:={perception_path}')
    if os.environ.get('LITE3_DETECTOR_MODEL'):
        args.append(f'detector_model:={os.environ["LITE3_DETECTOR_MODEL"]}')
    launch = subprocess.Popen(args, start_new_session=True, stdout=out,
                              stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node('lite3_mission_probe')
    rec = MissionRecord()
    now = [0.0]
    mounts = mount_statics(extrinsics)
    statics = dict(mounts)
    static_pub = node.create_publisher(TFMessage, '/tf_static', STATIC_QOS)
    state_pub = node.create_publisher(MissionState, '/mission/state',
                                      MISSION_STATE)
    current = ['']

    def set_state(name: str, t: float) -> None:
        if name == current[0]:
            return
        current[0] = name
        value = STATES.get(name, MissionState.STATE_EXPLORING) \
            if name != 'FINISHING' else MissionState.STATE_FINISHING
        state_pub.publish(MissionState(state=value))
        rec.states.append((t, name))

    def on_static(msg):
        for tf in msg.transforms:
            if arena is not None and tf.child_frame_id == 'arena':
                continue
            if tf.child_frame_id in mounts:
                continue
            statics[tf.child_frame_id] = tf
        static_pub.publish(TFMessage(transforms=list(statics.values())))

    def on_clock(msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9 - bag_start
        now[0] = t
        name = next((s for a, b, s in state_windows if a <= t <= b),
                    'EXPLORING')
        set_state(name, t)

    def on_request(msg):
        rec.requests.append((now[0], (msg.cell_x, msg.cell_y),
                             msg.request_id))

    def on_submission(msg):
        rec.submissions.append((now[0], {
            'task_id': msg.task_id, 'task_type': msg.task_type,
            'scene_type': msg.scene_type, 'label': msg.label,
            'pos': [round(msg.pos_x, 2), round(msg.pos_y, 2)]
            if msg.has_pos else None, 'message': msg.message,
            'provisional': msg.provisional}))

    def on_cell_map(msg):
        # Text markers 'scene [items] S<n>' at cell centres ('?' unresolved).
        scenes = {}
        for m in msg.markers:
            if m.ns != 'cells' or not m.text:
                continue
            cell = (int(round(m.pose.position.x / pitch)),
                    int(round(m.pose.position.y / pitch)))
            scenes[cell] = m.text.split()[0]
        if scenes:
            rec.scenes = scenes

    play = None
    try:
        if arena is not None:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = 'map', 'arena'
            (tf.transform.translation.x, tf.transform.translation.y,
             tf.transform.translation.z) = (float(v) for v in arena[:3, 3])
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = \
                matrix_quaternion(arena[:3, :3])
            statics['arena'] = tf
            static_pub.publish(TFMessage(transforms=list(statics.values())))
        node.create_subscription(TFMessage, BAG_STATIC, on_static, STATIC_QOS)
        # ros2 bag play publishes /clock best effort.
        node.create_subscription(Clock, '/clock', on_clock,
                                 qos_profile_sensor_data)
        node.create_subscription(MarkerArray, '/perception/debug/cell_map',
                                 on_cell_map, INTERNAL)
        node.create_subscription(SceneRequest, '/perception/scene_requests',
                                 on_request, INTERNAL)
        node.create_subscription(TaskSubmission,
                                 '/perception/task_submissions',
                                 on_submission, TASKS)
        deadline = time.monotonic() + READY_TIMEOUT_S
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.count_subscribers('/perception/task_submissions') >= 1 \
                    and node.count_publishers('/perception/located') >= 1:
                break
        else:
            raise RuntimeError('perception did not start')
        time.sleep(5.0)
        set_state('EXPLORING', 0.0)
        log(f'playing {bag}' + (f' until {stop_at_s:g} s' if stop_at_s
                                else ''))
        play = subprocess.Popen(
            ['ros2', 'bag', 'play', bag, '--clock', '--remap',
             f'/tf_static:={BAG_STATIC}'],
            start_new_session=True, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL)
        while play.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            if stop_at_s and now[0] >= stop_at_s:
                _stop(play)
                break
        rec.end_s = now[0]
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        set_state('FINISHING', now[0])
        end = time.monotonic() + 4.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        _stop(play)
        _stop(launch)
        if launch_log:
            out.close()
        node.destroy_node()
        rclpy.shutdown()
    return rec
