"""
P1 G3: bag replay, detector output rate per camera.

Plays a bag into perception_bag.launch.py and counts Detection2DArray
messages per camera. A camera's rate is the number of outputs divided by the
time span of its input images in the bag, so frames lost at start-up count
against it. Pass: every measured camera reaches 90% of its configured rate.

Environment:
  LITE3_BAG_WALK_CELLS   bag directory (required; the test skips without it,
                         and a skip does not pass the gate)
  LITE3_BAG_CAMERAS      comma-separated cameras to measure (default: all in
                         the cameras file). A subset is a developer check only.
  LITE3_BAG_CAMERAS_YAML cameras file for the replay (default: the installed
                         config/cameras.yaml), e.g. with compressed side topics

Run with a ROS_DOMAIN_ID that no live system uses, and ROS_LOCALHOST_ONLY=1.
"""

import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from lite3_perception.core.rate_stats import stamp_from_cdr
from lite3_perception.internal_qos import INTERNAL
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from vision_msgs.msg import Detection2DArray
import yaml

MIN_FRACTION = 0.9
READY_TIMEOUT_S = 60.0
DRAIN_S = 3.0
SHARE = get_package_share_directory('lite3_perception')


def _cameras(path):
    with open(path, 'r', encoding='utf-8') as f:
        cams = yaml.safe_load(f)['/**']['ros__parameters']['cameras']
    out = {}
    for name in cams['names']:
        c = cams[name]
        topic = c['image_topic'] + (
            '/compressed' if c['transport'] == 'compressed' else '')
        msg_type = ('sensor_msgs/msg/CompressedImage'
                    if c['transport'] == 'compressed'
                    else 'sensor_msgs/msg/Image')
        out[name] = (topic, msg_type, float(c['detector_rate_hz']))
    return out


def _stop(proc, timeout=15.0):
    if proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def test_bag_replay_rates():
    """Each measured camera publishes at >= 90% of its configured rate."""
    bag = os.environ.get('LITE3_BAG_WALK_CELLS', '')
    if not bag or not os.path.isdir(bag):
        pytest.skip('set LITE3_BAG_WALK_CELLS to the walk_cells bag '
                    '(a skip does not pass the P1 gate)')
    cameras_yaml = os.environ.get(
        'LITE3_BAG_CAMERAS_YAML',
        os.path.join(SHARE, 'config', 'cameras.yaml'))
    cameras = _cameras(cameras_yaml)
    selected = os.environ.get('LITE3_BAG_CAMERAS', '')
    if selected:
        names = [n.strip() for n in selected.split(',') if n.strip()]
        unknown = set(names) - set(cameras)
        assert not unknown, f'unknown cameras {unknown}'
        cameras = {n: cameras[n] for n in names}
        print(f'measuring a subset {names}: developer check, not the gate')

    launch = subprocess.Popen(
        ['ros2', 'launch', 'lite3_perception', 'perception_bag.launch.py',
         f'cameras_path:={cameras_yaml}'],
        start_new_session=True, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL)
    play = None
    rclpy.init()
    node = rclpy.create_node('p1_bag_rate_probe')
    inputs = {n: [] for n in cameras}
    outputs = {n: [] for n in cameras}
    try:
        for name, (topic, msg_type, _) in cameras.items():
            def on_input(data, name=name):
                sec, nsec = stamp_from_cdr(data)
                inputs[name].append(sec + nsec * 1e-9)

            def on_output(msg, name=name):
                st = msg.header.stamp
                outputs[name].append(st.sec + st.nanosec * 1e-9)
            node.create_subscription(get_message(msg_type), topic, on_input,
                                     qos_profile_sensor_data, raw=True)
            node.create_subscription(
                Detection2DArray, f'/perception/detections/{name}',
                on_output, INTERNAL)

        # Ready when the detector subscribes to every measured camera.
        deadline = time.monotonic() + READY_TIMEOUT_S
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(node.count_subscribers(t) >= 2
                   for t, _, _ in cameras.values()):
                break
        else:
            pytest.fail('detector did not subscribe to the camera topics')
        assert launch.poll() is None, 'perception launch exited'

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
        if play is not None:
            _stop(play)
        _stop(launch)
        node.destroy_node()
        rclpy.shutdown()

    failures = []
    for name, (topic, _, rate) in cameras.items():
        if len(inputs[name]) < 2:
            failures.append(f'{name}: no input on {topic} in the bag')
            continue
        first, last = min(inputs[name]), max(inputs[name])
        span = last - first
        n_out = len([s for s in outputs[name] if first <= s <= last])
        achieved = n_out / span if span > 0 else 0.0
        line = (f'{name}: input {len(inputs[name])} frames over {span:.1f} s '
                f'({len(inputs[name]) / span:.1f} Hz), output {n_out} '
                f'({achieved:.2f} Hz), target {rate:g} Hz, '
                f'{100 * achieved / rate:.0f}%')
        print(line)
        if achieved < MIN_FRACTION * rate:
            failures.append(line)
    assert not failures, '\n'.join(failures)
