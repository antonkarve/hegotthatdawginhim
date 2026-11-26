"""
P4 V2 and V4: scene_query_node against mock servers and recorded replies.

The node runs in this process. Its competition file points the course
backend, the only one allowed (rule update, 2026-11-26), at a mock, so no
real service is ever called.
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
from mock_vlm import GOOD, MockCourse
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


def _overrides(tmp, course_url, **changes):
    with open(os.path.join(SHARE, 'config', 'competition.yaml')) as f:
        comp = yaml.safe_load(f)
    comp['vlm']['course']['url'] = course_url
    comp_path = os.path.join(tmp, 'competition.yaml')
    with open(comp_path, 'w') as f:
        yaml.safe_dump(comp, f)
    with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
        p = yaml.safe_load(f)['scene_query']['ros__parameters']
    p.update(competition_path=comp_path,
             prompts_path=os.path.join(SHARE, 'config', 'prompts.yaml'),
             timeout_s=0.5, course_probe_period_s=0.2, box_cooldown_s=0.3,
             request_gap_s=0.05)
    p.update(changes)
    return [Parameter(k, value=v) for k, v in p.items()]


class Rig:
    def __init__(self, tmp, course, **changes):
        self.node = SceneQueryNode(parameter_overrides=_overrides(
            tmp, course, **changes))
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

    def box_request(self, rid, stamp=5.0, camera='front', priority=0,
                    size=(1280, 720)):
        msg = SceneBoxRequest(request_id=rid, camera=camera, box_width=1280,
                              box_height=720, priority=priority)
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = int(round((stamp % 1) * 1e9))
        msg.image.format = 'jpeg'
        msg.image.data = _jpeg(*size)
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
def env():
    rclpy.init()
    course = MockCourse()
    tmp = tempfile.mkdtemp(prefix='p4_')
    rigs = []

    def make(**changes):
        r = Rig(tmp, course.url, **changes)
        rigs.append(r)
        return r
    yield course, make, tmp
    for r in rigs:
        r.close()
    course.close()
    rclpy.shutdown()


def test_course_publishes_a_validated_result(env):
    course, make, _ = env
    r = make()
    r.request(7, (2, -1))
    assert wait(lambda: r.of('course', 7))
    (_, m), = r.of('course', 7)
    assert m.success and (m.cell_x, m.cell_y) == (2, -1)
    assert m.scene_type == 'kitchen' and list(m.object_labels) == ['food']
    assert m.confidence == pytest.approx(0.9) and m.raw_json == GOOD
    assert course.requests[0]['fields']['group_id'] == 'group09_80ob'
    assert 'kitchen, market' in course.requests[0]['fields']['prompt']
    assert [m.backend for _, m in r.results] == ['course']


@pytest.mark.parametrize('changes', [
    {'backends': ['course', 'cloud']},
    {'box_backends': ['cloud']},
])
def test_any_backend_but_the_course_server_is_refused(env, changes):
    """Rule update 2026-11-26: no other cloud VLM for scene understanding."""
    course, _, tmp = env
    with pytest.raises(SystemExit):
        SceneQueryNode(parameter_overrides=_overrides(tmp, course.url,
                                                      **changes))
    assert course.requests == []


def test_timeout_then_one_retry_then_failure(env):
    course, make, _ = env
    course.script = [('slow', 0.8, GOOD)]
    r = make(retries=1)
    r.request(1)
    assert wait(lambda: r.of('course', 1), 4.0)
    (_, m), = r.of('course', 1)
    assert not m.success and 'Timeout' in m.error
    assert len(course.requests) == 2


def test_a_429_refusal_is_sent_again(env):
    """Course server limits (12.5): a refusal is not a failure."""
    course, make, _ = env
    course.script = [('http', 429, {'success': False, 'error': {
        'code': 'group_busy', 'message': 'in progress'}}), ('ok', GOOD)]
    r = make()
    r.request(1)
    assert wait(lambda: r.of('course', 1))
    assert r.of('course', 1)[0][1].success and len(course.requests) == 2


def test_invalid_reply_is_no_answer(env):
    course, make, _ = env
    course.script = [('ok', '{"scene_type": "bedroom"}')]
    r = make()
    r.request(1)
    assert wait(lambda: r.of('course', 1))
    (_, m), = r.of('course', 1)
    assert not m.success and 'invalid reply' in m.error


def test_fenced_reply_is_unwrapped(env):
    course, make, _ = env
    course.script = [('ok', '```json\n' + GOOD + '\n```')]
    r = make()
    r.request(1)
    assert wait(lambda: r.of('course', 1))
    assert r.of('course', 1)[0][1].success


def test_breaker_opens_after_3_failures_and_closes_on_recovery(env):
    course, make, _ = env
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


def test_images_within_limit_and_one_in_flight(env):
    course, make, _ = env
    course.script = [('slow', 0.1, GOOD)]
    r = make(timeout_s=2.0)
    r.request(1, jpeg=_jpeg(1600, 900))    # too big: shrunk first
    for i in range(2, 4):
        r.request(i)
    assert wait(lambda: len(r.of('course')) == 3)
    assert course.max_concurrent == 1
    for req in course.requests:
        w, h = req['image_size']
        assert w <= 1024 and h <= 768
    assert course.requests[0]['image_size'] == (1024, 576)


def test_empty_or_broken_image_does_not_crash(env):
    course, make, _ = env
    r = make()
    r.request(1, jpeg=b'')
    r.request(2, jpeg=b'not a jpeg')
    assert wait(lambda: r.of('course', 2))
    assert r.node.context.ok()


def test_disabled_mode_sends_nothing(env):
    course, make, _ = env
    r = make(backend_mode='disabled')
    r.request(1)
    assert wait(lambda: r.of('course', 1))
    assert all(not m.success and 'disabled' in m.error
               for _, m in r.results)
    assert course.requests == []


def test_replay_mode_answers_from_recorded_replies(env):
    """V4: by cell, in order, last repeated, after the recorded latency."""
    course, make, tmp = env
    path = os.path.join(tmp, 'replies.jsonl')
    other = GOOD.replace('kitchen', 'market')
    with open(path, 'w') as f:
        # A cloud line, as in reply files recorded before 2026-11-26, is
        # ignored.
        for d in ({'backend': 'course', 'cell': [1, 0], 'ok': True,
                   'text': GOOD, 'latency_s': 0.3},
                  {'backend': 'course', 'cell': [1, 0], 'ok': True,
                   'text': other, 'latency_s': 0.0},
                  {'backend': 'cloud', 'cell': [1, 0], 'ok': True,
                   'text': GOOD, 'latency_s': 0.0}):
            f.write(json.dumps(d) + '\n')
    r = make(backend_mode='replay', replay_path=path)
    t0 = r.request(1)
    assert wait(lambda: r.of('course', 1))
    assert r.of('course', 1)[0][0] - t0 >= 0.25
    assert r.of('course', 1)[0][1].scene_type == 'kitchen'
    for rid in (2, 3):
        r.request(rid)
        assert wait(lambda: r.of('course', rid))
        assert r.of('course', rid)[0][1].scene_type == 'market'
    r.request(4, cell=(5, 5))
    assert wait(lambda: r.of('course', 4))
    assert not r.of('course', 4)[0][1].success
    assert not r.of('cloud')
    assert course.requests == []


BOXES = json.dumps({'items': [
    {'label': 'hand_tools', 'scene_type': 'clinic',
     'box_2d': [100, 200, 300, 400]},
    {'label': 'not_a_label', 'scene_type': 'clinic',
     'box_2d': [0, 0, 10, 10]}]})


def test_scene_box_reply_becomes_detections_in_box_pixels(env):
    course, make, _ = env
    course.script = [('ok', BOXES)]
    r = make(box_format='box2d')
    assert wait(lambda: r.box_pub.get_subscription_count() > 0)
    r.box_request(1)
    assert wait(lambda: r.boxes)
    out = r.boxes[0]
    assert out.header.frame_id == 'camera_color_optical_frame'
    assert out.header.stamp.sec == 5
    assert len(out.detections) == 1
    d = out.detections[0]
    assert d.results[0].hypothesis.class_id == 'vlm:hand_tools:clinic'
    assert d.bbox.center.position.x == pytest.approx(384.0)
    assert d.bbox.center.position.y == pytest.approx(144.0)
    assert (d.bbox.size_x, d.bbox.size_y) == pytest.approx((256.0, 144.0))
    (req,) = course.requests
    assert 'box_2d' in req['fields']['prompt']
    assert req['image_size'] == (1024, 576)      # shrunk to the limit
    assert r.results == []                        # no SceneResult


XYXY = json.dumps({'items': [
    {'label': 'hand_tools', 'scene_type': 'clinic',
     'box': [205, 58, 410, 173]}]})          # pixels of the 1024 x 576 sent


def test_pixel_boxes_by_default_in_frame_pixels(env):
    """box_format xyxy_px: asked in the sent image, published in box size."""
    course, make, _ = env
    course.script = [('ok', XYXY)]
    r = make()
    assert wait(lambda: r.box_pub.get_subscription_count() > 0)
    r.box_request(1)
    assert wait(lambda: r.boxes)
    d = r.boxes[0].detections[0]
    assert d.results[0].hypothesis.class_id == 'vlm:hand_tools:clinic'
    # 1024 x 576 sent, 1280 x 720 box size: x 1.25
    assert d.bbox.center.position.x == pytest.approx(384.375)
    assert d.bbox.center.position.y == pytest.approx(144.375)
    (req,) = course.requests
    assert '1024 x 576' in req['fields']['prompt']
    assert '"box_2d"' not in req['fields']['prompt']


def test_box_and_cell_requests_one_at_a_time_box_first(env):
    """One request in progress per group; a waiting box goes before a cell."""
    course, make, _ = env
    course.script = [('slow', 0.6, GOOD), ('ok', XYXY), ('ok', GOOD)]
    r = make(timeout_s=2.0, box_timeout_s=2.0)
    assert wait(lambda: r.box_pub.get_subscription_count() > 0)
    r.request(1)
    time.sleep(0.2)                       # cell 1 in progress
    r.request(2)
    time.sleep(0.05)
    r.box_request(3)
    assert wait(lambda: r.of('course', 2) and r.boxes, 5.0)
    kinds = ['box' if 'items' in q['fields']['prompt'] else 'cell'
             for q in course.requests]
    assert kinds == ['cell', 'box', 'cell']
    assert course.max_concurrent == 1


def test_scene_box_replay_by_camera_and_stamp(env):
    course, make, tmp = env
    path = os.path.join(tmp, 'box_replies.jsonl')
    with open(path, 'w') as f:
        f.write(json.dumps({'kind': 'box', 'backend': 'course',
                            'camera': 'front', 'stamp': 5.0, 'ok': True,
                            'text': BOXES, 'latency_s': 0.0}) + '\n')
    r = make(backend_mode='replay', replay_path=path, box_format='box2d')
    assert wait(lambda: r.box_pub.get_subscription_count() > 0)
    r.box_request(1, stamp=9.0)
    r.box_request(2, stamp=5.0)
    assert wait(lambda: r.boxes)
    time.sleep(0.3)
    assert len(r.boxes) == 1 and r.boxes[0].header.stamp.sec == 5
    assert course.requests == []


def test_targeted_box_goes_before_clock_box_and_cell(env):
    """Plan P9b T4: priorities targeted (2), clock box (1), cell (0)."""
    course, make, _ = env
    course.script = [('slow', 0.6, GOOD), ('ok', XYXY), ('ok', XYXY),
                     ('ok', GOOD)]
    r = make(timeout_s=2.0, box_timeout_s=2.0)
    assert wait(lambda: r.box_pub.get_subscription_count() > 0)
    r.request(1)
    time.sleep(0.2)                       # cell 1 in progress
    r.request(2)
    r.box_request(3)                      # clock box, 1280 x 720
    time.sleep(0.05)
    r.box_request(4, camera='left', priority=1, size=(640, 480))
    assert wait(lambda: r.of('course', 2) and len(course.requests) == 4,
                5.0)
    kinds = ['cell' if 'items' not in q['fields']['prompt'] else
             ('target' if q['image_size'] == (640, 480) else 'box')
             for q in course.requests]
    assert kinds == ['cell', 'target', 'box', 'cell']
    assert course.max_concurrent == 1
