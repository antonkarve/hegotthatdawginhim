"""
P5 gates S2-S5: scoring_client_node against a mock scoring server.

The node runs in this process with parameters from config/perception.yaml,
overridden for short timeouts and a competition file that points at the
mock. Everything is local (127.0.0.1); nothing reaches a real server.
"""

import json
import os
import tempfile
import threading
import time

from ament_index_python.packages import get_package_share_directory
from lite3_interfaces.msg import Report
from lite3_perception.contract_qos import ALERTS
from lite3_perception.internal_qos import TASKS
from lite3_perception.nodes.scoring_client_node import ScoringClientNode
from lite3_perception_interfaces.msg import TaskStatus, TaskSubmission
from mock_scoring import ACCEPTED, MockScoring, rejected
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String
import yaml

SHARE = get_package_share_directory('lite3_perception')
TIMEOUT_S = 0.5


def _competition_file(tmp, url, group_id='group09_80ob'):
    with open(os.path.join(SHARE, 'config', 'competition.yaml')) as f:
        data = yaml.safe_load(f)
    data['scoring'] = {'urls': {'A': url + '_A', 'B': url + '_B'},
                       'arena': 'A'}
    data['group_id'] = group_id
    path = os.path.join(tmp, f'competition_{group_id}.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(data, f)
    return path


def _overrides(competition, log_dir, dry_run=False, probe_period_s=0.2,
               arena=''):
    with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
        base = yaml.safe_load(f)['scoring_client']['ros__parameters']
    base.update(competition_path=competition, log_dir=log_dir,
                timeout_s=TIMEOUT_S, backoff_s=[0.1, 0.2, 0.4],
                backoff_max_s=0.5, probe_period_s=probe_period_s,
                dry_run=dry_run, arena=arena)
    return [Parameter(k, value=v) for k, v in base.items()]


class Harness:
    """The node, a probe node and an executor spinning in a thread."""

    def __init__(self, mock, tmp, dry_run=False, probe_period_s=0.2,
                 arena=''):
        self.log_dir = os.path.join(tmp, 'log')
        comp = _competition_file(tmp, mock.url)
        self.node = ScoringClientNode(parameter_overrides=_overrides(
            comp, self.log_dir, dry_run, probe_period_s, arena))
        self.probe = rclpy.create_node('scoring_probe')
        self.statuses, self.alerts = [], []
        self.probe.create_subscription(TaskStatus, '/perception/task_status',
                                       self.statuses.append, TASKS)
        self.probe.create_subscription(String, '/perception/alerts',
                                       lambda m: self.alerts.append(m.data),
                                       ALERTS)
        self.pub = self.probe.create_publisher(
            TaskSubmission, '/perception/task_submissions', TASKS)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.probe)
        self._thread = threading.Thread(target=self.executor.spin,
                                        daemon=True)
        self._thread.start()
        assert wait(lambda: self.pub.get_subscription_count() > 0)

    def submit(self, task='M03', scene='kitchen', pos=(1.02, 0.0),
               task_type='survivor', label='', message=''):
        self.pub.publish(TaskSubmission(
            task_id=task, task_type=task_type, scene_type=scene, label=label,
            has_pos=pos is not None, pos_x=pos[0] if pos else 0.0,
            pos_y=pos[1] if pos else 0.0, message=message))

    def of(self, task, status=None):
        return [s for s in list(self.statuses) if s.task_id == task
                and (status is None or s.status == status)]

    def log(self):
        with open(self.node._log.path) as f:
            return [json.loads(line) for line in f]

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.probe.destroy_node()


def wait(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return cond()


@pytest.fixture
def env():
    rclpy.init()
    mock = MockScoring()
    tmp = tempfile.mkdtemp(prefix='p5_')
    harnesses = []

    def make(**kw):
        h = Harness(mock, tmp, **kw)
        harnesses.append(h)
        return h
    yield mock, make
    for h in harnesses:
        h.close()
    mock.close()
    rclpy.shutdown()


def test_accepted_body_and_log(env):
    mock, make = env
    h = make()
    h.submit('M04', '', None, 'qr', message='My friend is in the market.')
    assert wait(lambda: h.of('M04', Report.STATUS_ACCEPTED))
    assert h.of('M04')[0].status == Report.STATUS_PENDING
    (req,) = mock.requests
    assert req['path'] == '/task_report_A'      # scoring.arena default
    assert req['content_type'] == 'application/json'
    assert json.loads(req['body']) == {
        'group_id': 'group09_80ob', 'task_id': 'M04', 'task_type': 'qr',
        'scene_type': '', 'label': '', 'pos': None,
        'message': 'My friend is in the market.'}
    kinds = [r['kind'] for r in h.log() if r.get('task_id') == 'M04']
    assert kinds == ['request', 'response']
    assert h.log()[-1]['status_code'] == 200


@pytest.mark.parametrize('reply, reason', [
    (rejected(200), 'Invalid scene_type'),
    (rejected(400, 'Invalid label'), 'Invalid label'),
    ((404, 'Not Found', 0.0), 'HTTP 404'),
])
def test_rejected_not_retried_and_alerted(env, reply, reason):
    mock, make = env
    mock.script = [reply]
    h = make()
    h.submit()
    assert wait(lambda: h.of('M03', Report.STATUS_REJECTED))
    time.sleep(0.6)
    assert len(mock.requests) == 1
    assert reason in h.of('M03', Report.STATUS_REJECTED)[0].detail
    # Status and alert are separate topics: no order between them.
    assert wait(lambda: any('REJECTED' in a and reason in a
                            for a in h.alerts))


@pytest.mark.parametrize('first', [
    (200, ACCEPTED[1], TIMEOUT_S + 0.4),          # timeout
    (500, 'oops', 0.0),                            # 5xx
    (502, '', 0.0),
    (200, '<html>not json</html>', 0.0),           # unparseable
])
def test_failing_then_retried_until_accepted(env, first):
    mock, make = env
    mock.script = [first, first, ACCEPTED]
    h = make()
    h.submit()
    assert wait(lambda: h.of('M03', Report.STATUS_ACCEPTED), 8.0)
    failing = h.of('M03', Report.STATUS_FAILING)
    assert [s.attempts for s in failing] == [1, 2]
    assert h.of('M03', Report.STATUS_ACCEPTED)[0].attempts == 3
    assert len(mock.requests) == 3
    gaps = [b['t'] - a['t'] for a, b in zip(mock.requests,
                                            mock.requests[1:])]
    assert gaps[0] >= 0.1 and gaps[1] >= 0.2       # backoff


def test_newer_payload_supersedes_retrying_one(env):
    mock, make = env
    mock.script = [(500, 'down', 0.0), ACCEPTED]
    h = make()
    h.submit(scene='kitchen')
    assert wait(lambda: h.of('M03', Report.STATUS_FAILING))
    h.submit(scene='market')
    assert wait(lambda: h.of('M03', Report.STATUS_ACCEPTED))
    time.sleep(0.8)
    scenes = [b['scene_type'] for b in mock.bodies('M03')]
    assert scenes == ['kitchen', 'market']           # kitchen never resent


def test_accepted_payload_never_resent(env):
    mock, make = env
    h = make()
    h.submit()
    assert wait(lambda: h.of('M03', Report.STATUS_ACCEPTED))
    h.submit()
    assert wait(lambda: len(h.of('M03', Report.STATUS_ACCEPTED)) == 2)
    assert 'not resent' in h.of('M03', Report.STATUS_ACCEPTED)[1].detail
    time.sleep(0.3)
    assert len(mock.requests) == 1


def test_one_request_in_flight_in_queue_order(env):
    mock, make = env
    mock.script = [(200, ACCEPTED[1], 0.15)]
    h = make()
    for task in ('M03', 'M05'):
        h.submit(task)
    h.submit('M04', '', None, 'qr', message='hello')
    assert wait(lambda: len(mock.requests) == 3
                and h.of('M04', Report.STATUS_ACCEPTED), 5.0)
    assert mock.max_concurrent == 1
    assert [b['task_id'] for b in mock.bodies()] == ['M03', 'M05', 'M04']


def test_invalid_payload_not_sent(env):
    mock, make = env
    h = make()
    h.submit(scene='bedroom')
    assert wait(lambda: h.of('M03', Report.STATUS_INVALID))
    assert 'scene_type' in h.of('M03')[0].detail
    assert wait(lambda: any('INVALID' in a for a in h.alerts))
    time.sleep(0.3)
    assert mock.requests == []
    # The probe thread logs its first health result at its own time, so it
    # may come before or after the invalid record; it is not a submission.
    submissions = [r for r in h.log() if r['kind'] != 'health']
    assert submissions[-1]['kind'] == 'invalid'


def test_practice_feedback_in_detail(env):
    mock, make = env
    body = json.loads(ACCEPTED[1])
    body.update(scene_type=True, pos=False)
    mock.script = [(200, json.dumps(body), 0.0)]
    h = make()
    h.submit()
    assert wait(lambda: h.of('M03', Report.STATUS_ACCEPTED))
    detail = h.of('M03', Report.STATUS_ACCEPTED)[0].detail
    assert 'practice: scene_type=true pos=false' in detail


def test_dry_run_sends_nothing(env):
    """S3: nothing sent; DRY_RUN status; log written."""
    mock, make = env
    h = make(dry_run=True)
    h.submit()
    assert wait(lambda: h.of('M03', Report.STATUS_DRY_RUN))
    time.sleep(0.5)
    assert mock.requests == [] and mock.health_requests == 0
    assert h.log()[-1]['kind'] == 'dry_run'
    assert json.loads(h.of('M03')[0].payload_json)['group_id'] == \
        'group09_80ob'


def test_startup_refused_with_placeholder_unless_dry_run(env):
    """S4."""
    mock, _ = env
    tmp = tempfile.mkdtemp(prefix='p5_s4_')
    comp = _competition_file(tmp, mock.url, 'group00_XXXX')
    with pytest.raises(SystemExit) as e:
        ScoringClientNode(parameter_overrides=_overrides(comp, tmp))
    assert e.value.code == 1
    node = ScoringClientNode(parameter_overrides=_overrides(
        comp, tmp, dry_run=True))
    node.destroy_node()
    real = _competition_file(tmp, mock.url, 'group09_80ob')
    node = ScoringClientNode(parameter_overrides=_overrides(real, tmp))
    node.destroy_node()


def test_arena_selects_endpoint(env):
    """Arena B posts to the B endpoint; an unknown arena refuses to start."""
    mock, make = env
    h = make(arena='B')
    h.submit('M04', '', None, 'qr', message='My friend is in the market.')
    assert wait(lambda: h.of('M04', Report.STATUS_ACCEPTED))
    assert [r['path'] for r in mock.requests] == ['/task_report_B']
    tmp = tempfile.mkdtemp(prefix='p5_arena_')
    comp = _competition_file(tmp, mock.url)
    with pytest.raises(SystemExit) as e:
        ScoringClientNode(parameter_overrides=_overrides(
            comp, tmp, arena='C'))
    assert e.value.code == 1


def test_health_transitions_alert_once_each(env):
    """S5: one alert per change; the first healthy result is not one."""
    mock, make = env
    h = make()
    assert wait(lambda: mock.health_requests >= 2)
    assert h.alerts == []
    mock.health_code = 503
    assert wait(lambda: any('UNHEALTHY' in a for a in h.alerts))
    n = mock.health_requests
    assert wait(lambda: mock.health_requests >= n + 2)
    mock.health_code = 200
    assert wait(lambda: any(a.endswith('healthy') and 'UN' not in a
                            for a in h.alerts))
    assert wait(lambda: mock.health_requests >= n + 5)
    assert len(h.alerts) == 2


def test_hanging_probe_does_not_delay_submission(env):
    """S5: the probe runs on its own thread."""
    mock, make = env
    mock.health_delay_s = 2.0
    h = make()
    assert wait(lambda: mock.health_requests >= 1)
    t0 = time.monotonic()
    h.submit()
    assert wait(lambda: h.of('M03', Report.STATUS_ACCEPTED))
    assert mock.requests[0]['t'] - t0 < 0.5
