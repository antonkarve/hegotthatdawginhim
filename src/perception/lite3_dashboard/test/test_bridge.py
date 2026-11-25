"""
D-A4 (stage 1 part): the ROS bridge fills the model and publishes nothing.

Runs on an isolated domain with ROS_LOCALHOST_ONLY=1, publishing perception's
contract samples and fake mission_nav and launch_seq messages.
"""

import glob
import os
import random
import time

os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))

from lite3_interfaces.msg import LaunchStatus, MissionState, Report  # noqa: E402
from lite3_perception_interfaces.msg import TaskStatus  # noqa: E402
from rcl_interfaces.msg import Log  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosidl_runtime_py.set_message import set_message_fields  # noqa: E402
from std_msgs.msg import Header, String  # noqa: E402
import yaml  # noqa: E402

from lite3_dashboard.core.model import RunModel  # noqa: E402
from lite3_dashboard.ros_bridge import RosThread  # noqa: E402

SAMPLES = os.path.join(os.path.dirname(__file__), '..', '..', 'lite3_perception',
                       'samples', 'contract')


def _latched(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _sample(path, cls):
    with open(path, encoding='utf-8') as f:
        d = yaml.safe_load(f)
    d.get('header', {}).pop('stamp', None)
    msg = cls()
    set_message_fields(msg, d)
    return msg


def _wait(pred, timeout=10.0):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(0.1)
    return False


def test_bridge_fills_model(cfg):
    rclpy.init()
    model = RunModel()
    # Publishers first: latched topics must reach a late subscriber.
    pub_node = rclpy.create_node('fake_robot')
    p_state = pub_node.create_publisher(MissionState, '/mission/state', _latched(1))
    p_start = pub_node.create_publisher(Header, '/mission/start', _latched(1))
    p_launch = pub_node.create_publisher(LaunchStatus, '/launch_seq/status', _latched(1))
    p_rep = pub_node.create_publisher(Report, '/reports', _latched(20))
    p_ts = pub_node.create_publisher(TaskStatus, '/perception/task_status', _latched(20))
    p_alert = pub_node.create_publisher(String, '/perception/alerts', _latched(20))
    p_log = pub_node.create_publisher(Log, '/rosout', 100)

    p_state.publish(MissionState(state=MissionState.STATE_EXPLORING))
    start = Header()
    start.stamp.sec = 1000
    p_start.publish(start)
    p_launch.publish(LaunchStatus(status=LaunchStatus.STATUS_ALIGNING, error_px=-12.0,
                                  confidence=0.8, reason='rotating'))
    for path in sorted(glob.glob(os.path.join(SAMPLES, 'reports', '*_pending.yaml'))):
        p_rep.publish(_sample(path, Report))
    for path in sorted(glob.glob(os.path.join(SAMPLES, 'reports', '*_accepted.yaml'))):
        p_rep.publish(_sample(path, Report))
    p_ts.publish(TaskStatus(task_id='M01', status=2, attempts=3, payload_json='{"a": 1}'))
    p_alert.publish(String(data='M02 rejected: bad label'))

    ros = RosThread(model, cfg['topics'], 30)
    ros.start()
    try:
        assert _wait(lambda: len(model.snapshot().tasks) == 5
                     and all(t.status_name == 'ACCEPTED' for t in model.snapshot().tasks)
                     and model.snapshot().alerts)
        # rosout: published after discovery (volatile); INFO filtered out.
        assert _wait(lambda: ros.node.count_publishers('/rosout') >= 1)
        time.sleep(0.5)
        p_log.publish(Log(level=20, name='reporter', msg='info line'))
        p_log.publish(Log(level=40, name='mission_control', msg='Nav2 goal failed'))
        assert _wait(lambda: any(a.source == 'mission_control'
                                 for a in model.snapshot().alerts))
        s = model.snapshot()
        assert s.mission_state == MissionState.STATE_EXPLORING
        assert s.mission_start == 1000.0
        assert s.launch.status_name == 'ALIGNING' and s.launch.error_px == -12.0
        m01 = next(t for t in s.tasks if t.task_id == 'M01')
        assert m01.cell == (2, -1) and m01.label == 'hand_tools'
        assert m01.attempts == 3 and m01.payload == '{"a": 1}'
        assert not any(a.text == 'info line' for a in s.alerts)
        assert any(a.source == 'perception/alerts' and 'rejected' in a.text
                   for a in s.alerts)
        # Read-only: no publisher of ours except rclpy's parameter events.
        pubs = ros.node.get_publisher_names_and_types_by_node('lite3_dashboard', '/')
        assert [name for name, _ in pubs] == ['/parameter_events']
    finally:
        ros.stop()
        pub_node.destroy_node()
