"""
P7: perception and mission_nav launched together on a bag (spec 15, P7).

Starts perception_bag.launch.py and lite3_mission's mission_nav_bag.launch.py
on an isolated domain, plays a walk bag for LITE3_JOINT_SECONDS, and checks
the contract topics of docs/SPEC.md section 7.1 in the graph (as `ros2
topic info -v` shows them). Pass: both sections start (no launch exits);
every contract topic has its producer's publisher with the contract
reliability and durability (depth is not in the graph; test_contract.py);
/perception/hints, /perception/attention and /mission/state have a
subscriber in the other section with compatible QoS.
Environment: LITE3_BAG_WALK_CELLS; LITE3_JOINT_SECONDS (default 40). Skips
if lite3_mission is not built. Run with ROS_LOCALHOST_ONLY=1 and an unused
ROS_DOMAIN_ID. A skip does not pass the gate.
"""

import os
import signal
import subprocess
import time

from ament_index_python.packages import (
    get_package_share_directory, PackageNotFoundError)
from lite3_perception import contract_qos
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

PERCEPTION_NODES = {'detector', 'lidar_fusion', 'qr_reader', 'scene_query',
                    'reporter', 'scoring_client'}
# topic: (producer section, contract QoS, consumer section or None)
CONTRACT = {
    '/reports': ('perception', contract_qos.REPORTS, None),
    '/reports/markers': ('perception', contract_qos.REPORT_MARKERS, None),
    '/perception/alerts': ('perception', contract_qos.ALERTS, None),
    '/perception/hints': ('perception', contract_qos.HINTS, 'mission_nav'),
    '/perception/attention': ('perception', contract_qos.ATTENTION,
                              'mission_nav'),
    '/mission/state': ('mission_nav', contract_qos.MISSION_STATE,
                       'perception'),
}


def _stop(proc, timeout=15.0):
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def _section(node_name: str) -> str:
    return 'perception' if node_name in PERCEPTION_NODES else 'mission_nav'


def _compatible(pub, sub) -> bool:
    """Return True if the subscriber can receive from the publisher."""
    if sub.reliability == ReliabilityPolicy.RELIABLE and \
            pub.reliability != ReliabilityPolicy.RELIABLE:
        return False
    if sub.durability == DurabilityPolicy.TRANSIENT_LOCAL and \
            pub.durability != DurabilityPolicy.TRANSIENT_LOCAL:
        return False
    return True


def test_joint_launch_contract_topics(tmp_path):
    """Both sections up; contract topics connected with the contract QoS."""
    bag = os.environ.get('LITE3_BAG_WALK_CELLS', '')
    if not bag or not os.path.isdir(bag):
        pytest.skip('set LITE3_BAG_WALK_CELLS (a skip does not pass P7)')
    try:
        get_package_share_directory('lite3_mission')
    except PackageNotFoundError:
        pytest.skip('lite3_mission is not built (a skip does not pass P7)')
    from lite3_perception.replay import bag_cameras_yaml
    seconds = float(os.environ.get('LITE3_JOINT_SECONDS', '40'))
    cameras = bag_cameras_yaml(bag, str(tmp_path / 'cameras.yaml'))
    log = open(tmp_path / 'launch.log', 'w')
    perception = subprocess.Popen(
        ['ros2', 'launch', 'lite3_perception', 'perception_bag.launch.py',
         f'cameras_path:={cameras}'],
        start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    mission = subprocess.Popen(
        ['ros2', 'launch', 'lite3_mission', 'mission_nav_bag.launch.py'],
        start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    play = None
    rclpy.init()
    node = rclpy.create_node('p7_joint_probe')
    pubs, subs = {}, {}
    try:
        time.sleep(15.0)
        play = subprocess.Popen(
            ['ros2', 'bag', 'play', bag, '--clock'], start_new_session=True,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        for topic in CONTRACT:
            pubs[topic] = node.get_publishers_info_by_topic(topic)
            subs[topic] = node.get_subscriptions_info_by_topic(topic)
        exited = {name: p.poll() for name, p in
                  (('perception', perception), ('mission_nav', mission))
                  if p.poll() is not None}
    finally:
        for p in (play, mission, perception):
            _stop(p)
        node.destroy_node()
        rclpy.shutdown()
        log.close()

    failures = []
    if exited:
        failures.append(f'launch exited early: {exited}')
    for topic, (producer, qos, consumer) in CONTRACT.items():
        mine = [p for p in pubs[topic] if _section(p.node_name) == producer]
        names = sorted({p.node_name for p in pubs[topic]})
        print(f'{topic}: publishers {names}, subscribers '
              f'{sorted({s.node_name for s in subs[topic]})}')
        if not mine:
            failures.append(f'{topic}: no {producer} publisher')
            continue
        # Discovery carries reliability and durability, not history depth
        # (always 0 in the graph on Humble); test_contract.py checks depth.
        for p in mine:
            q = p.qos_profile
            if (q.reliability, q.durability) != \
                    (qos.reliability, qos.durability):
                failures.append(f'{topic}: {p.node_name} QoS '
                                f'{q.reliability.name} {q.durability.name}, '
                                f'contract {qos.reliability.name} '
                                f'{qos.durability.name}')
        if consumer:
            theirs = [s for s in subs[topic]
                      if _section(s.node_name) == consumer
                      and s.node_name != 'p7_joint_probe']
            if not theirs:
                failures.append(f'{topic}: no {consumer} subscriber')
            elif not any(_compatible(p.qos_profile, s.qos_profile)
                         for p in mine for s in theirs):
                failures.append(f'{topic}: QoS of {consumer} subscriber '
                                f'incompatible')
    assert not failures, '\n'.join(failures)
