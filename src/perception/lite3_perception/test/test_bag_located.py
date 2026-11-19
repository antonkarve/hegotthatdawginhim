"""
P2 G3: bag replay, share of persistent detections that get a position.

Plays a walk_cells bag into perception_bag.launch.py and listens to
/perception/located. Detections are tracked per camera in image space with
core/tracking.py and the reporter's persistence settings (plan Q5). Pass:
at least 80% of persistent detections have a position (target).

The bag must contain /tf messages (a navigation package running, spec 15)
and the cameras' images, lidar and /tf_static. The arena frame comes from
the bag's /tf_static if tools/arena_frame.py ran during recording;
otherwise LITE3_BASE_HEIGHT starts it for the replay.

Environment:
  LITE3_BAG_WALK_CELLS   bag directory (required; the test skips without it,
                         and a skip does not pass the gate)
  LITE3_BAG_CAMERAS_YAML cameras file for the replay (default: installed)
  LITE3_BASE_HEIGHT      standing base_link height (m), if the bag has no arena

Run with a ROS_DOMAIN_ID that no live system uses, and ROS_LOCALHOST_ONLY=1.
"""

import os
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from lite3_perception.core.geometry import Box
from lite3_perception.core.tracking import Tracker
from lite3_perception.internal_qos import INTERNAL
from lite3_perception_interfaces.msg import LocatedDetectionArray
import pytest
import rclpy
import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
import yaml

MIN_FRACTION = 0.8
READY_TIMEOUT_S = 60.0
DRAIN_S = 3.0
SHARE = get_package_share_directory('lite3_perception')
TOOLS = os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'tools')


def _bag_facts(bag):
    """(message counts by topic, True if /tf_static holds an arena frame)."""
    info = rosbag2_py.Info().read_metadata(bag, '')
    counts = {t.topic_metadata.name: t.message_count
              for t in info.topics_with_message_count}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    arena = False
    while reader.has_next():
        _, data, _ = reader.read_next()
        if any(t.child_frame_id == 'arena'
               for t in deserialize_message(data, TFMessage).transforms):
            arena = True
    return counts, arena


def _tracking():
    with open(os.path.join(SHARE, 'config', 'perception.yaml'), 'r') as f:
        p = yaml.safe_load(f)['reporter']['ros__parameters']
    return dict(iou_threshold=p['track_iou'], persist_frames=p['persist_frames'],
                persist_window_s=p['persist_window_s'],
                max_age_s=p['track_max_age_s'])


def _stop(proc, timeout=15.0):
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def test_bag_replay_positions():
    """At least 80% of persistent detections get a position."""
    bag = os.environ.get('LITE3_BAG_WALK_CELLS', '')
    if not bag or not os.path.isdir(bag):
        pytest.skip('set LITE3_BAG_WALK_CELLS to the walk_cells bag '
                    '(a skip does not pass the P2 gate)')
    counts, has_arena = _bag_facts(bag)
    assert counts.get('/tf', 0) > 0, (
        f'{bag} has no /tf messages; P2 needs a bag recorded with a '
        'navigation package running (spec 15)')
    base_height = os.environ.get('LITE3_BASE_HEIGHT', '')
    if not has_arena and not base_height:
        pytest.skip('the bag has no arena frame; set LITE3_BASE_HEIGHT '
                    '(a skip does not pass the P2 gate)')
    cameras_yaml = os.environ.get(
        'LITE3_BAG_CAMERAS_YAML', os.path.join(SHARE, 'config', 'cameras.yaml'))

    procs = [subprocess.Popen(
        ['ros2', 'launch', 'lite3_perception', 'perception_bag.launch.py',
         f'cameras_path:={cameras_yaml}'],
        start_new_session=True, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL)]
    if not has_arena:
        procs.append(subprocess.Popen(
            [sys.executable, os.path.join(TOOLS, 'arena_frame.py'),
             '--base-height', base_height, '--ros-args', '-p',
             'use_sim_time:=true'],
            start_new_session=True, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL))
    play = None
    rclpy.init()
    node = rclpy.create_node('p2_bag_located_probe')
    settings = _tracking()
    trackers = {}
    totals = {}
    try:
        def on_located(msg):
            dets = msg.detections
            if not dets:
                return
            cam = dets[0].camera
            tracker = trackers.setdefault(cam, Tracker(**settings))
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            boxes = [(d.class_name, Box(d.bbox.center.position.x,
                                        d.bbox.center.position.y,
                                        d.bbox.size_x, d.bbox.size_y))
                     for d in dets]
            t = totals.setdefault(cam, [0, 0, 0])
            for d, a in zip(dets, tracker.update(stamp, boxes)):
                t[0] += 1
                if a.persistent:
                    t[1] += 1
                    t[2] += int(d.has_position)
        node.create_subscription(LocatedDetectionArray, '/perception/located',
                                 on_located, INTERNAL)

        deadline = time.monotonic() + READY_TIMEOUT_S
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.count_publishers('/perception/located') >= 1:
                break
        else:
            pytest.fail('lidar_fusion did not start')
        assert procs[0].poll() is None, 'perception launch exited'

        play = subprocess.Popen(['ros2', 'bag', 'play', bag, '--clock'],
                                start_new_session=True,
                                stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
        while play.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
        end = time.monotonic() + DRAIN_S
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        _stop(play)
        for p in procs:
            _stop(p)
        node.destroy_node()
        rclpy.shutdown()

    all_persistent = sum(t[1] for t in totals.values())
    all_positioned = sum(t[2] for t in totals.values())
    for cam, (n, persistent, positioned) in sorted(totals.items()):
        share = positioned / persistent if persistent else float('nan')
        print(f'{cam}: {n} detections, {persistent} persistent, '
              f'{positioned} with a position ({100 * share:.0f}%)')
    assert all_persistent > 0, 'no persistent detections in the replay'
    share = all_positioned / all_persistent
    print(f'all cameras: {all_positioned} of {all_persistent} persistent '
          f'detections positioned ({100 * share:.0f}%), target '
          f'{100 * MIN_FRACTION:.0f}%')
    assert share >= MIN_FRACTION
