"""
P4 V2 and V4: scene_query_node against mock servers and recorded replies.

The node runs in this process. Its competition file points the course
backend at a mock; cloud_url points Gemini at another. The API key is a
test value set here, so no real service is ever called.
"""

import json
import os
import tempfile
import threading
import time

import cv2
from ament_index_python.packages import get_package_share_directory
from lite3_perception.contract_qos import ALERTS
from lite3_perception.internal_qos import INTERNAL
from lite3_perception.nodes.scene_query_node import SceneQueryNode
from lite3_perception_interfaces.msg import (
    SceneBoxRequest, SceneRequest, SceneResult)
from mock_vlm import GOOD, MockCourse, MockGemini
import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray
import yaml

SHARE = get_package_share_directory('lite3_perception')


def _jpeg(w=1024, h=768):
    return cv2.imencode('.jpg', np.full((h, w, 3), 90, np.uint8))[1] \
        .tobytes()


def _overrides(tmp, course_url, cloud_url, **changes):
    with open(os.path.join(SHARE, 'config', 'competition.yaml')) as f:
        comp = yaml.safe_load(f)
    comp['vlm']['course']['url'] = course_url
    comp['vlm']['cloud']['api_key_env'] = 'LITE3_TEST_VLM_KEY'
    comp_path = os.path.join(tmp, 'competition.yaml')
    with open(comp_path, 'w') as f:
        yaml.safe_dump(comp, f)
    with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
        p = yaml.safe_load(f)['scene_query']['ros__parameters']
    p.update(competition_path=comp_path,
             prompts_path=os.path.join(SHARE, 'config', 'prompts.yaml'),
             cloud_url=cloud_url, timeout_s=0.5, course_probe_period_s=0.2,
             cloud_cooldown_s=0.3)
    p.update(changes)
    return [Parameter(k, value=v) for k, v in p.items()]


class Rig:
    def __init__(self, tmp, course, cloud, **changes):
        self.node = SceneQueryNode(parameter_overrides=_overrides(
            tmp, course, cloud, **changes))
        self.probe = rclpy.create_node('sq_probe')
        self.results, self.alerts = [], []
        self.probe.create_subscription(
            SceneResult, '/perception/scene_results',
            lambda m: self.results.append((time.monotonic(), m)), INTERNAL)
        self.probe.create_subscription(
            String, '/perception/alerts',
            lambda m: self.alerts.append(m.data), ALERTS)
        self.pub = self.probe.create_publisher(
            SceneRequest, '/perception/scene_requests', INTERNAL)
        self.box_pub = self.probe.create_publisher(
            SceneBoxRequest, '/perception/scene_box_requests', INTERNAL)
        self.boxes = []
        self.probe.create_subscription(
            Detection2DArray, '/perception/scene_boxes/front',
            self.boxes.append, INTERNAL)
        self.ex = MultiThreadedExecutor()
        self.ex.add_node(self.node)
        self.ex.add_node(self.probe)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        assert wait(lambda: self.pub.get_subscription_count() > 0)

    def request(self, rid, cell=(1, 0), jpeg=None):
        msg = SceneRequest(request_id=rid, cell_x=cell[0], cell_y=cell[1],
                           cameras=['left', 'front'])
        msg.image.format = 'jpeg'
        msg.image.data = _jpeg() if jpeg is None else jpeg
        self.pub.publish(msg)
        return time.monotonic()

    def box_request(self, rid, stamp=5.0, camera='front'):
        msg = SceneBoxRequest(request_id=rid, camera=camera, box_width=1280,
                              box_height=720)
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = int(round((stamp % 1) * 1e9))
        msg.image.format = 'jpeg'
        msg.image.data = _jpeg(1280, 720)
        self.box_pub.publish(msg)

    def of(self, backend, rid=None):
        return [(t, m) for t, m in list(self.results) if m.backend == backend
                and (rid is None or m.request_id == rid)]

    def close(self):
        self.ex.shutdown()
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
def env(monkeypatch):
    monkeypatch.setenv('LITE3_TEST_VLM_KEY', 'TEST-KEY')
    rclpy.init()
    course, cloud = MockCourse(), MockGemini()
    tmp = tempfile.mkdtemp(prefix='p4_')
    rigs = []

    def make(**changes):
        r = Rig(tmp, course.url, cloud.url, **changes)
        rigs.append(r)
        return r
    yield course, cloud, make, tmp
    for r in rigs:
        r.close()
    course.close()
    cloud.close()
    rclpy.shutdown()


def test_each_backend_publishes_its_own_validated_result(env):
    course, cloud, make, _ = env
    r = make()
    r.request(7, (2, -1))
    assert wait(lambda: r.of('course', 7) and r.of('cloud', 7))
    for backend in ('course', 'cloud'):
        (_, m), = r.of(backend, 7)
        assert m.success and (m.cell_x, m.cell_y) == (2, -1)
        assert m.scene_type == 'kitchen' and list(m.object_labels) == \
            ['food']
        assert m.confidence == pytest.approx(0.9) and m.raw_json == GOOD
    assert course.requests[0]['fields']['group_id'] == 'group09_80ob'
    assert 'kitchen, market' in course.requests[0]['fields']['prompt']
    assert cloud.requests[0]['key'] == 'TEST-KEY'


def test_slow_backend_does_not_delay_the_other(env):
    course, cloud, make, _ = env
    course.script = [('slow', 0.45, GOOD)]
    r = make()
    t0 = r.request(1)
    assert wait(lambda: r.of('cloud', 1))
    assert r.of('cloud', 1)[0][0] - t0 < 0.3
    assert not r.of('course', 1)
    assert wait(lambda: r.of('course', 1))


def test_timeout_then_one_retry_then_failure(env):
    course, cloud, make, _ = env
    course.script = [('slow', 0.8, GOOD)]
    r = make()
    r.request(1)
    assert wait(lambda: r.of('course', 1), 4.0)
    (_, m), = r.of('course', 1)
    assert not m.success and 'Timeout' in m.error
    assert len(course.requests) == 2


def test_invalid_reply_is_no_answer(env):
    course, cloud, make, _ = env
    cloud.script = [('ok', '{"scene_type": "bedroom"}')]
    r = make()
    r.request(1)
    assert wait(lambda: r.of('cloud', 1))
    (_, m), = r.of('cloud', 1)
    assert not m.success and 'invalid reply' in m.error


def test_fenced_reply_is_unwrapped(env):
    course, cloud, make, _ = env
    cloud.script = [('ok', '```json\n' + GOOD + '\n```')]
    r = make()
    r.request(1)
    assert wait(lambda: r.of('cloud', 1))
    assert r.of('cloud', 1)[0][1].success


def test_breaker_opens_after_3_failures_and_closes_on_recovery(env):
    course, cloud, make, _ = env
    course.script = [('http', 500, {})]
    course.health_code = 503
    r = make(retries=0)
    for i in range(3):
        r.request(i)
        assert wait(lambda: r.of('course', i))
    assert wait(lambda: any('course circuit breaker opened' in a
                            for a in r.alerts))
    n = len(course.requests)
    r.request(10)
    assert wait(lambda: r.of('course', 10))
    assert 'breaker open' in r.of('course', 10)[0][1].error
    assert len(course.requests) == n
    course.health_code = 200
    course.script = [('ok', GOOD)]
    assert wait(lambda: any('course circuit breaker closed' in a
                            for a in r.alerts), 3.0)
    r.request(11)
    assert wait(lambda: r.of('course', 11) and r.of('course', 11)[0][1]
                .success)
    # The cloud backend was never affected.
    assert all(m.success for _, m in r.of('cloud'))


def test_cloud_breaker_cooldown_trial(env):
    course, cloud, make, _ = env
    cloud.script = [('http', 503, {})]
    r = make(retries=0)
    for i in range(3):
        r.request(i)
        assert wait(lambda: r.of('cloud', i))
    assert wait(lambda: any('cloud circuit breaker opened' in a
                            for a in r.alerts))
    cloud.script = [('ok', GOOD)]
    time.sleep(0.35)                       # cooldown
    r.request(20)
    assert wait(lambda: r.of('cloud', 20) and r.of('cloud', 20)[0][1]
                .success)
    assert any('cloud circuit breaker closed' in a for a in r.alerts)


def test_images_within_limit_and_one_in_flight(env):
    course, cloud, make, _ = env
    course.script = [('slow', 0.1, GOOD)]
    cloud.script = [('slow', 0.1, GOOD)]
    r = make(timeout_s=2.0)
    r.request(1, jpeg=_jpeg(1600, 900))    # too big: shrunk first
    for i in range(2, 4):
        r.request(i)
    assert wait(lambda: len(r.of('course')) == 3 and len(r.of('cloud'))
                == 3)
    for mock in (course, cloud):
        assert mock.max_concurrent == 1
        for req in mock.requests:
            w, h = req['image_size']
            assert w <= 1024 and h <= 768
    assert course.requests[0]['image_size'] == (1024, 576)


def test_missing_key_turns_cloud_off_with_alert(env, monkeypatch):
    course, cloud, make, _ = env
    monkeypatch.delenv('LITE3_TEST_VLM_KEY')
    r = make()
    assert any('no API key' in a for a in r.alerts) or wait(
        lambda: any('no API key' in a for a in r.alerts))
    r.request(1)
    assert wait(lambda: r.of('cloud', 1) and r.of('course', 1))
    assert not r.of('cloud', 1)[0][1].success and cloud.requests == []


def test_empty_or_broken_image_does_not_crash(env):
    course, cloud, make, _ = env
    r = make()
    r.request(1, jpeg=b'')
    r.request(2, jpeg=b'not a jpeg')
    assert wait(lambda: r.of('course', 2) and r.of('cloud', 2))
    assert r.node.context.ok()


def test_disabled_mode_sends_nothing(env):
    course, cloud, make, _ = env
    r = make(backend_mode='disabled')
    r.request(1)
    assert wait(lambda: r.of('cloud', 1) and r.of('course', 1))
    assert all(not m.success and 'disabled' in m.error
               for _, m in r.results)
    assert course.requests == [] and cloud.requests == []


def test_replay_mode_answers_from_recorded_replies(env):
    """V4: by cell, in order, last repeated, after the recorded latency."""
    course, cloud, make, tmp = env
    path = os.path.join(tmp, 'replies.jsonl')
    other = GOOD.replace('kitchen', 'market')
    with open(path, 'w') as f:
        for d in ({'backend': 'cloud', 'cell': [1, 0], 'ok': True,
                   'text': GOOD, 'latency_s': 0.3},
                  {'backend': 'cloud', 'cell': [1, 0], 'ok': True,
                   'text': other, 'latency_s': 0.0},
                  {'backend': 'course', 'cell': [1, 0], 'ok': False,
                   'text': '', 'latency_s': 0.0}):
            f.write(json.dumps(d) + '\n')
    r = make(backend_mode='replay', replay_path=path)
    t0 = r.request(1)
    assert wait(lambda: r.of('cloud', 1) and r.of('course', 1))
    assert r.of('cloud', 1)[0][0] - t0 >= 0.25
    assert r.of('cloud', 1)[0][1].scene_type == 'kitchen'
    assert not r.of('course', 1)[0][1].success
    for rid in (2, 3):
        r.request(rid)
        assert wait(lambda: r.of('cloud', rid))
        assert r.of('cloud', rid)[0][1].scene_type == 'market'
    r.request(4, cell=(5, 5))
    assert wait(lambda: r.of('cloud', 4))
    assert not r.of('cloud', 4)[0][1].success
    assert course.requests == [] and cloud.requests == []


BOXES = json.dumps({'items': [
    {'label': 'medical_kit', 'scene_type': 'clinic',
     'box_2d': [100, 200, 300, 400]},
    {'label': 'not_a_label', 'scene_type': 'clinic',
     'box_2d': [0, 0, 10, 10]}]})


def test_scene_box_reply_becomes_detections_in_box_pixels(env):
    course, cloud, make, _ = env
    cloud.script = [('ok', BOXES)]
    r = make()
    assert wait(lambda: r.box_pub.get_subscription_count() > 0)
    r.box_request(1)
    assert wait(lambda: r.boxes)
    out = r.boxes[0]
    assert out.header.frame_id == 'camera_color_optical_frame'
    assert out.header.stamp.sec == 5
    assert len(out.detections) == 1
    d = out.detections[0]
    assert d.results[0].hypothesis.class_id == 'vlm:medical_kit:clinic'
    assert d.bbox.center.position.x == pytest.approx(384.0)
    assert d.bbox.center.position.y == pytest.approx(144.0)
    assert (d.bbox.size_x, d.bbox.size_y) == pytest.approx((256.0, 144.0))
    req = cloud.requests[0]
    assert 'items' in req['config']['responseJsonSchema']['properties']
    assert req['image_size'] == (1280, 720)      # cloud: not shrunk
    assert course.requests == []                  # box_backends: cloud
    assert r.results == []                        # no SceneResult


def test_scene_box_replay_by_camera_and_stamp(env):
    course, cloud, make, tmp = env
    path = os.path.join(tmp, 'box_replies.jsonl')
    with open(path, 'w') as f:
        f.write(json.dumps({'kind': 'box', 'backend': 'cloud',
                            'camera': 'front', 'stamp': 5.0, 'ok': True,
                            'text': BOXES, 'latency_s': 0.0}) + '\n')
    r = make(backend_mode='replay', replay_path=path)
    assert wait(lambda: r.box_pub.get_subscription_count() > 0)
    r.box_request(1, stamp=9.0)
    r.box_request(2, stamp=5.0)
    assert wait(lambda: r.boxes)
    time.sleep(0.3)
    assert len(r.boxes) == 1 and r.boxes[0].header.stamp.sec == 5
    assert cloud.requests == []
