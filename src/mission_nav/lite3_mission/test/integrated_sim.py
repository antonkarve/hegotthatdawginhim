#!/usr/bin/env python3
"""
One simulated competition run with perception in the loop (not a test).

Not collected by pytest and not a gate test: it needs perception's packages
built in the same workspace, which mission_nav's own tests must not. It
starts:

- the simulation as test_v63_sim_competition does (arena_v63, stairs with
  rails, nothing about the layout configured), with Gazebo rendering the
  lidar, the front camera and the two side cameras, and the props of
  props/arena_v63.yaml;
- perception's launch file (detector, lidar fusion, QR reader, scene
  query, reporter, scoring client in dry run) and its static side-camera
  frames, with a copy of its parameters changed for the simulation only:
  scenes from the cell queries (the scene boxes need about three VLM
  replies a second), the course backend alone, a longer VLM timeout;
- tools/claude_vlm_server.py as the course VLM server (--vlm claude), or
  no VLM (--vlm disabled).

A probe records the mission (cells passed, states, true poses), every
message on perception's topics as JSON lines, and a camera frame every few
seconds, into --out. Nothing here is sent to the course servers.

    python3 integrated_sim.py --out <dir> [--vlm claude --claude <binary>]
        [--stairs-hint perception|injected] [--session-s 720]
"""

import argparse
import json
import math
import os
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import (
    ExecuteProcess, IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing.actions
import numpy as np
import rclpy
from rosidl_runtime_py import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arenas  # noqa: E402
from sim_helpers import cell_of, sim_description, SimRecord  # noqa: E402

ARENA = 'arena_v63'
STAIRS = (4, 1)
PROPS = os.path.join(HERE, 'props', 'arena_v63.yaml')
VLM_PORT = 8765
WALL_RGB = '0.24 0.24 0.26'         # dark grey panels, as in the test arena
RECORD_PREFIXES = ('/perception/', '/reports')
SKIP_TYPES = ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
              'visualization_msgs/msg/MarkerArray',
              'nav_msgs/msg/OccupancyGrid')
CAMERAS = {'front': '/camera/color/image_raw',
           'left': '/cam_left/image_raw', 'right': '/cam_right/image_raw'}
FRAME_PERIOD_S = 8.0
PERCEPTION_WAIT_S = 120.0
# Perception starts after mission_nav's nodes: many participants opening
# shared-memory ports at the same moment collide (history 2026-11-25).
PERCEPTION_DELAY_S = 12.0


def perception_configs(out: str, vlm: str) -> dict:
    """Write the simulation's copies of perception's parameters."""
    share = get_package_share_directory('lite3_perception')
    with open(os.path.join(share, 'config', 'perception.yaml')) as f:
        params = yaml.safe_load(f)
    sq = params['scene_query']['ros__parameters']
    sq.update({'backends': ['course'], 'timeout_s': 45.0, 'retries': 0,
               'scene_box_requests_topic': ''})
    rp = params['reporter']['ros__parameters']
    rp.update({'scene_source': 'cells', 'scene_box_requests_topic': ''})
    with open(os.path.join(share, 'config', 'competition.yaml')) as f:
        comp = yaml.safe_load(f)
    comp['vlm']['course']['url'] = f'http://127.0.0.1:{VLM_PORT}'
    paths = {'perception_path': os.path.join(out, 'perception_sim.yaml'),
             'competition_path': os.path.join(out, 'competition_sim.yaml')}
    with open(paths['perception_path'], 'w') as f:
        yaml.safe_dump(params, f)
    with open(paths['competition_path'], 'w') as f:
        yaml.safe_dump(comp, f)
    paths['extrinsics'] = os.path.join(share, 'config', 'calibration',
                                       'extrinsics.yaml')
    paths['launch'] = os.path.join(share, 'launch', 'perception.launch.py')
    paths['vlm_mode'] = 'live' if vlm == 'claude' else 'disabled'
    return paths


def description(a, cfg: dict) -> launch.LaunchDescription:
    """Return the simulation, perception and the VLM server."""
    sim = sim_description(
        ARENA, competition=True, slice_on=True, gz=True, gz_camera=True,
        gz_side_cameras=cfg['extrinsics'],
        robot_env={'FAKE_ROBOT_3D': 'v63', 'FAKE_ROBOT_PROPS': PROPS,
                   'FAKE_ROBOT_WALL_RGB': WALL_RGB})
    actions = [e for e in sim.entities
               if not isinstance(e, launch_testing.actions.ReadyToTest)]
    if a.vlm == 'claude':
        actions.append(ExecuteProcess(
            cmd=['python3', os.path.join(HERE, '..', '..', 'tools',
                                         'claude_vlm_server.py'),
                 '--claude', a.claude, '--port', str(VLM_PORT),
                 '--model', a.model, '--work', os.path.join(a.out, 'vlm')],
            output='screen'))
    actions += [TimerAction(period=PERCEPTION_DELAY_S, actions=[
        Node(package='lite3_perception', executable='static_frames_node',
             name='static_frames', output='screen',
             parameters=[{'extrinsics_path': cfg['extrinsics']}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(cfg['launch']),
            launch_arguments={
                'perception_path': cfg['perception_path'],
                'competition_path': cfg['competition_path'],
                'vlm_mode': cfg['vlm_mode'],
                'vlm_record_path': os.path.join(a.out, 'vlm_replies.jsonl'),
                'dry_run': 'true',
                'publish_debug_image': 'true'}.items()),
    ])]
    return launch.LaunchDescription(actions)


class Probe:
    """Records the run: the mission, perception's messages, camera frames."""

    def __init__(self, out: str) -> None:
        """Create the recorder node (rclpy is initialised by SimRecord)."""
        self.out = out
        self.rec = SimRecord()
        self.node = self.rec.node
        self.t0 = time.monotonic()
        self.counts = {}
        self._subs = {}
        self._log = open(os.path.join(out, 'perception.jsonl'), 'w')
        self._frame_t = {}
        self._frames = os.path.join(out, 'frames')
        os.makedirs(self._frames, exist_ok=True)

    def _t(self) -> float:
        return round(time.monotonic() - self.t0, 2)

    def watch_topics(self) -> None:
        """Subscribe to perception's topics as they appear."""
        for name, types in self.node.get_topic_names_and_types():
            if name in self._subs or not types:
                continue
            kind = types[0]
            if name.startswith(RECORD_PREFIXES) and kind not in SKIP_TYPES:
                self._subs[name] = self.node.create_subscription(
                    get_message(kind), name,
                    lambda m, n=name: self._on_message(n, m), 50)
            elif kind in SKIP_TYPES[:2] and (
                    name in CAMERAS.values()
                    or name.startswith('/perception/debug/')):
                self._subs[name] = self.node.create_subscription(
                    get_message(kind), name,
                    lambda m, n=name, k=kind: self._on_image(n, k, m), 2)

    def _on_message(self, name: str, msg) -> None:
        self.counts[name] = self.counts.get(name, 0) + 1
        pose = self.rec.poses[-1] if self.rec.poses else None
        self._log.write(json.dumps({
            't': self._t(), 'topic': name,
            'robot': None if pose is None else [round(v, 2) for v in pose],
            'msg': message_to_ordereddict(msg)}) + '\n')

    def _on_image(self, name: str, kind: str, msg) -> None:
        now = time.monotonic()
        if now - self._frame_t.get(name, -1e9) < FRAME_PERIOD_S:
            return
        self._frame_t[name] = now
        import cv2
        if kind.endswith('CompressedImage'):
            img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8),
                               cv2.IMREAD_COLOR)
        elif msg.encoding in ('rgb8', 'bgr8'):
            img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.step)[:, :3 * msg.width].reshape(
                msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                img = img[:, :, ::-1]
        else:
            return
        if img is None:
            return
        pose = self.rec.poses[-1] if self.rec.poses else (0.0, 0.0)
        tag = name.strip('/').replace('/', '_')
        cv2.imwrite(os.path.join(
            self._frames, f'{tag}_{self._t():06.1f}_x{pose[0]:.2f}_'
            f'y{pose[1]:.2f}_yaw{math.degrees(self.rec.yaw):.0f}.jpg'), img)

    def spin_until(self, condition, limit_s: float) -> bool:
        """Spin, watching for new topics; True if condition() came true."""
        end = time.monotonic() + limit_s
        last = 0.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if time.monotonic() - last > 2.0:
                last = time.monotonic()
                self.watch_topics()
            if condition():
                return True
        return False

    def close(self) -> None:
        """Close the log and the node."""
        self._log.close()
        self.rec.close()


def run(a, service: launch.LaunchService, result: dict) -> None:
    """Record one run, then stop the launch (runs in its own thread)."""
    probe = Probe(a.out)
    rec = probe.rec
    try:
        from lite3_interfaces.msg import Hint
        from lite3_mission_nav_common import contract_qos
        if a.stairs_hint == 'injected':
            pub = rec.node.create_publisher(Hint, '/perception/hints',
                                            contract_qos.HINTS)

            def send() -> None:
                h = Hint()
                h.header.frame_id = 'arena'
                h.header.stamp = rec.node.get_clock().now().to_msg()
                h.hint_id, h.kind, h.confidence = 1, Hint.KIND_STAIRS, 0.9
                h.near_cell_x, h.near_cell_y = STAIRS
                h.far_cell_x, h.far_cell_y = STAIRS
                pub.publish(h)

            rec.node.create_timer(2.0, send)
        ready = probe.spin_until(
            lambda: '/perception/located' in probe._subs
            and all(t in probe._subs for t in CAMERAS.values()),
            PERCEPTION_WAIT_S)
        result['perception_ready'] = ready
        probe.spin_until(lambda: False, 10.0)       # models loaded, TF up
        probe.t0 = time.monotonic()
        rec.start()
        t_start = time.monotonic()
        states = []
        done = probe.spin_until(
            lambda: len(rec.states) > 1 and rec.locked
            and time.monotonic() - t_start > 5.0, a.session_s)
        probe.spin_until(lambda: False, a.settle_s)  # late VLM replies
        states = [s for _, s in rec.states]
        spec = arenas.arena_v63()
        result.update({
            'finished': done, 'run_s': round(time.monotonic() - t_start, 1),
            'cells_passed': sorted(rec.passed),
            'cells_total': len(spec.cells), 'states': states,
            'final_cell': rec.final_cell, 'collisions': rec.collisions,
            'leg_contact_steps': rec.leg_contacts,
            'true_pose_at_end': [round(v, 2) for v in rec.poses[-1]]
            if rec.poses else None,
            'true_cell_at_end': cell_of(*rec.poses[-1]) if rec.poses
            else None,
            'messages': dict(sorted(probe.counts.items())),
            'topics_recorded': sorted(probe._subs)})
    except Exception as e:                           # noqa: B902
        result['error'] = f'{type(e).__name__}: {e}'
    finally:
        with open(os.path.join(a.out, 'summary.json'), 'w') as f:
            json.dump(result, f, indent=1)
        probe.close()
        service.shutdown()


def main() -> int:
    """Run once and write the record."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--out', required=True)
    ap.add_argument('--vlm', choices=('claude', 'disabled'),
                    default='disabled')
    ap.add_argument('--claude', default=os.environ.get('CLAUDE_BIN', ''),
                    help='Claude Code binary, for --vlm claude')
    ap.add_argument('--model', default='claude-opus-5-5')
    ap.add_argument('--stairs-hint', choices=('perception', 'injected'),
                    default='perception',
                    help='injected: a stairs hint is sent as in the '
                         'competition test; perception: only its own')
    ap.add_argument('--session-s', type=float, default=720.0)
    ap.add_argument('--settle-s', type=float, default=30.0)
    a = ap.parse_args()
    if a.vlm == 'claude' and not os.path.isfile(a.claude):
        ap.error('--vlm claude needs --claude <binary> (or CLAUDE_BIN)')
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    cfg = perception_configs(a.out, a.vlm)
    service = launch.LaunchService(argv=[])
    service.include_launch_description(description(a, cfg))
    result = {'arena': ARENA, 'vlm': a.vlm, 'stairs_hint': a.stairs_hint}
    thread = threading.Thread(target=run, args=(a, service, result),
                              daemon=True)
    thread.start()
    service.run()
    thread.join(timeout=20.0)
    print(json.dumps(result, indent=1))
    return 0 if result.get('finished') else 1


if __name__ == '__main__':
    sys.exit(main())
