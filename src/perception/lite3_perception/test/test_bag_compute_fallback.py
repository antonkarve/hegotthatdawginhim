"""
P7 (added): compute fallback on one machine (spec 6.8, 15 P7).

Runs perception_bag.launch.py compute:=workstation (everything except the
detector, plus image_relay) and perception_workstation.launch.py (the
detector on the relay frames) together on a walk_cells bag. Pass:
  - no detector in the NUC launch: exactly one /detector (the workstation
    one) and an /image_relay in the graph;
  - detections at >= 90% of each camera's configured rate;
  - the share of located detections with a position within 5 points of
    compute:=onboard on the same bag (LITE3_ONBOARD_CACHE: a replay cache
    of the same bag and code, from tools/people_sweep.py or the bag tests);
  - an image_relay started with another build_commit raises the commit
    mismatch alert;
  - stopping the workstation launch raises the reporter's detection-loss
    alert within detections_timeout_s + 1 s.
Environment: LITE3_BAG_WALK_CELLS, LITE3_ONBOARD_CACHE. Run with
ROS_LOCALHOST_ONLY=1 and an unused ROS_DOMAIN_ID. A skip does not pass.
"""

import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from lite3_perception.contract_qos import ALERTS
from lite3_perception.internal_qos import INTERNAL
from lite3_perception_interfaces.msg import LocatedDetectionArray
import pytest
import rclpy
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray
import yaml

SHARE = get_package_share_directory('lite3_perception')
MIN_FRACTION = 0.9
LOCATED_TOLERANCE = 0.05
READY_TIMEOUT_S = 90.0
STOP_AT_FRACTION = 0.7          # of the bag, then stop the workstation


def _stop(proc, timeout=15.0):
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def _located_share(records) -> float:
    surv = [r for r in records if r.class_name == 'survivor']
    return sum(r.has_position for r in surv) / len(surv) if surv else 0.0


def test_compute_fallback_on_one_machine(tmp_path):
    """The workstation split works and degrades as the spec says."""
    bag = os.environ.get('LITE3_BAG_WALK_CELLS', '')
    cache = os.environ.get('LITE3_ONBOARD_CACHE', '')
    if not bag or not os.path.isdir(bag) or not os.path.isfile(cache):
        pytest.skip('set LITE3_BAG_WALK_CELLS and LITE3_ONBOARD_CACHE '
                    '(a skip does not pass the P7 gate)')
    import rosbag2_py
    from lite3_perception.replay import bag_cameras_yaml, load_replay
    from lite3_perception.replay import _record
    onboard = _located_share(load_replay(cache)[0])
    cameras_path = bag_cameras_yaml(bag, str(tmp_path / 'cameras.yaml'))
    with open(cameras_path) as f:
        cams = yaml.safe_load(f)['/**']['ros__parameters']['cameras']
    rates = {n: float(cams[n]['detector_rate_hz']) for n in cams['names']}
    with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
        timeout = yaml.safe_load(f)['reporter']['ros__parameters'][
            'detections_timeout_s']
    info = rosbag2_py.Info().read_metadata(bag, '')
    duration = info.duration.nanoseconds / 1e9
    bag_start = info.starting_time.nanoseconds / 1e9

    log = open(tmp_path / 'launch.log', 'w')
    nuc = subprocess.Popen(
        ['ros2', 'launch', 'lite3_perception', 'perception_bag.launch.py',
         f'cameras_path:={cameras_path}', 'compute:=workstation'],
        start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    ws = subprocess.Popen(
        ['ros2', 'launch', 'lite3_perception',
         'perception_workstation.launch.py', 'use_sim_time:=true',
         f'cameras_path:={cameras_path}'],
        start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    play = bad_relay = None
    rclpy.init()
    node = rclpy.create_node('p7_fallback_probe')
    outputs = {n: [] for n in rates}
    records = []
    alerts = []
    try:
        for name in rates:
            node.create_subscription(
                Detection2DArray, f'/perception/detections/{name}',
                lambda m, n=name: outputs[n].append(
                    m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
                INTERNAL)
        node.create_subscription(
            LocatedDetectionArray, '/perception/located',
            lambda m: records.extend(_record(d, bag_start)
                                     for d in m.detections), INTERNAL)
        node.create_subscription(
            String, '/perception/alerts',
            lambda m: alerts.append((time.monotonic(), m.data)), ALERTS)
        deadline = time.monotonic() + READY_TIMEOUT_S
        names = set()
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            names = {n for n, _ in node.get_node_names_and_namespaces()}
            if {'image_relay', 'detector', 'reporter',
                    'lidar_fusion'} <= names:
                break
        else:
            pytest.fail(f'nodes did not start: {sorted(names)}')
        detectors = [n for n, _ in node.get_node_names_and_namespaces()
                     if n == 'detector']
        assert len(detectors) == 1, f'{len(detectors)} detectors'
        time.sleep(8.0)                       # model load, commit check
        play = subprocess.Popen(['ros2', 'bag', 'play', bag, '--clock'],
                                start_new_session=True,
                                stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
        t_play = time.monotonic()
        stop_at = t_play + STOP_AT_FRACTION * duration
        while play.poll() is None and time.monotonic() < stop_at:
            rclpy.spin_once(node, timeout_sec=0.05)
        stop_bag_t = (time.monotonic() - t_play)
        _stop(ws)
        t_stopped = time.monotonic()
        while play.poll() is None and \
                time.monotonic() < t_stopped + timeout + 5.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        # A relay with another commit, while the workstation is down: it
        # cannot read the commit, which is the same alert path; start the
        # workstation detector again to check the mismatch message itself.
        ws = subprocess.Popen(
            ['ros2', 'launch', 'lite3_perception',
             'perception_workstation.launch.py', 'use_sim_time:=true',
             f'cameras_path:={cameras_path}'],
            start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        time.sleep(8.0)
        # Its parameters under a wildcard key, as the node is renamed.
        with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
            relay_params = yaml.safe_load(f)['image_relay']['ros__parameters']
        relay_params = dict(relay_params, build_commit='0000000',
                            relay_topic_prefix='/perception/relay_check')
        check_yaml = tmp_path / 'relay_check.yaml'
        with open(check_yaml, 'w') as f:
            yaml.safe_dump({'/**': {'ros__parameters': relay_params}}, f)
        bad_relay = subprocess.Popen(
            ['ros2', 'run', 'lite3_perception', 'image_relay_node',
             '--ros-args', '-r', '__node:=image_relay_check',
             '--params-file', str(check_yaml),
             '--params-file', cameras_path],
            start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        end = time.monotonic() + 15.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        for p in (bad_relay, play, ws, nuc):
            _stop(p)
        node.destroy_node()
        rclpy.shutdown()
        log.close()

    failures = []
    first_stamp = min((min(v) for v in outputs.values() if v), default=0.0)
    for name, rate in rates.items():
        stamps = [s for s in outputs[name] if s - first_stamp <= stop_bag_t]
        span = (max(stamps) - min(stamps)) if len(stamps) > 1 else 0.0
        achieved = (len(stamps) - 1) / span if span > 0 else 0.0
        line = (f'{name}: {len(stamps)} detection messages over {span:.1f} s'
                f' = {achieved:.2f} Hz, target {rate:g} Hz')
        print(line)
        if achieved < MIN_FRACTION * rate:
            failures.append(line)
    share = _located_share(records)
    print(f'located share: workstation {share:.3f}, onboard {onboard:.3f}')
    if abs(share - onboard) > LOCATED_TOLERANCE:
        failures.append(f'located share {share:.3f} vs onboard '
                        f'{onboard:.3f}')
    loss = [t - t_stopped for t, a in alerts
            if t > t_stopped and 'stopped' in a and 'detections' in a]
    print(f'detection-loss alert {loss[0]:.1f} s after the stop' if loss
          else 'no detection-loss alert')
    if not loss or loss[0] > timeout + 1.0:
        failures.append(f'detection-loss alert: {loss[:1]} (limit '
                        f'{timeout + 1.0:g} s)')
    mismatch = [a for _, a in alerts if 'commit mismatch' in a]
    print(f'commit alerts: {mismatch or "none"}')
    if not mismatch:
        failures.append('no commit mismatch alert')
    assert not failures, '\n'.join(failures)
