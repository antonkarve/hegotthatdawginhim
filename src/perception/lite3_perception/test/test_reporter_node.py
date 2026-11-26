"""
P6 R3: reporter_node with scripted inputs, a mock VLM and dry_run scoring.

Runs the reporter and a dry_run scoring_client in this process. The probe
publishes the robot's pose on /tf, located detections, QR decodes and
mission states, answers every SceneRequest like a backend (scripted per
cell), and checks the TaskSubmission sequence, hints, attention requests
and alerts. Nothing leaves the machine.
"""

import math
import os
import tempfile
import threading
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from lite3_interfaces.msg import AttentionRequest, Hint, MissionState, Report
from lite3_perception.contract_qos import (
    ALERTS, ATTENTION, HINTS, MISSION_START, MISSION_STATE, REPORTS)
from lite3_perception.internal_qos import INTERNAL, TASKS
from lite3_perception.nodes.reporter_node import ReporterNode
from lite3_perception.nodes.scoring_client_node import ScoringClientNode
from lite3_perception_interfaces.msg import (
    LocatedDetection, LocatedDetectionArray, QrDecode, SceneBoxRequest,
    SceneRequest, SceneResult, TaskStatus, TaskSubmission)
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Header, String
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage
from vision_msgs.msg import Detection2DArray
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray
import yaml

SHARE = get_package_share_directory('lite3_perception')
BRINGUP = get_package_share_directory('lite3_bringup')
PITCH = 1.02


def _flatten(d, prefix=''):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from _flatten(v, f'{prefix}{k}.')
        else:
            yield f'{prefix}{k}', v


def _params(node, **changes):
    with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
        p = yaml.safe_load(f)[node]['ros__parameters']
    if node == 'reporter':
        with open(os.path.join(SHARE, 'config', 'cameras.yaml')) as f:
            cams = yaml.safe_load(f)['/**']['ros__parameters']
        for name in cams['cameras']['names']:
            cams['cameras'][name]['image_topic'] = f'/rtest/{name}/image'
            cams['cameras'][name]['transport'] = 'raw'
        p.update(dict(_flatten(cams)))
        p.update(competition_path=os.path.join(SHARE, 'config',
                                               'competition.yaml'),
                 arena_path=os.path.join(BRINGUP, 'config', 'arena.yaml'),
                 map_topic='', detections_timeout_s=1.0,
                 scene_min_requests=1, scene_source='cells',
                 scene_box_requests_topic='',
                 # These tests are about the decisions, not the gate: collect
                 # from the start as a bag replay does (the gate tests below
                 # set it false).
                 report_before_start=True)
    p.update(changes)
    return [Parameter(k, value=v) for k, v in p.items()]


SCENES = {(1, 0): ('kitchen', ['food'], [], True),
          (2, 0): ('market', [], [], True),
          (3, 0): ('clinic', ['hand_tools'], ['high_voltage'], False)}


class Rig:
    def __init__(self, **changes):
        tmp = tempfile.mkdtemp(prefix='p6_')
        self.reporter = ReporterNode(parameter_overrides=_params(
            'reporter', **changes))
        self.scoring = ScoringClientNode(parameter_overrides=_params(
            'scoring_client', competition_path=os.path.join(
                SHARE, 'config', 'competition.yaml'), dry_run=True,
            log_dir=tmp))
        self.probe = rclpy.create_node('reporter_probe')
        pr = self.probe
        self.subs, self.status, self.hints, self.att = [], [], [], []
        self.alerts, self.requests = [], []
        pr.create_subscription(TaskSubmission, '/perception/task_submissions',
                               self.subs.append, TASKS)
        pr.create_subscription(TaskStatus, '/perception/task_status',
                               self.status.append, TASKS)
        pr.create_subscription(Hint, '/perception/hints', self.hints.append,
                               HINTS)
        pr.create_subscription(AttentionRequest, '/perception/attention',
                               self.att.append, ATTENTION)
        pr.create_subscription(String, '/perception/alerts',
                               lambda m: self.alerts.append(m.data), ALERTS)
        self.reports = {}
        pr.create_subscription(
            Report, '/reports',
            lambda m: self.reports.__setitem__(m.task_id, m), REPORTS)
        pr.create_subscription(SceneRequest, '/perception/scene_requests',
                               self._answer, INTERNAL)
        self.tf_pub = pr.create_publisher(TFMessage, '/tf', 10)
        self.located = pr.create_publisher(
            LocatedDetectionArray, '/perception/located', INTERNAL)
        self.qr = pr.create_publisher(QrDecode, '/perception/qr', INTERNAL)
        self.results = pr.create_publisher(
            SceneResult, '/perception/scene_results', INTERNAL)
        self.state = pr.create_publisher(MissionState, '/mission/state',
                                         MISSION_STATE)
        self.start = pr.create_publisher(Header, '/mission/start',
                                         MISSION_START)
        self.reporting = []
        pr.create_subscription(String, '/perception/reporting',
                               lambda m: self.reporting.append(m.data),
                               MISSION_STATE)
        self.dets = {c: pr.create_publisher(
            Detection2DArray, f'/perception/detections/{c}', INTERNAL)
            for c in ('front', 'left', 'right')}
        self.images = {c: pr.create_publisher(
            Image, f'/rtest/{c}/image', qos_profile_sensor_data)
            for c in ('front', 'left', 'right')}
        self.ex = MultiThreadedExecutor()
        for n in (self.reporter, self.scoring, pr):
            self.ex.add_node(n)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        self.t = 1000.0
        self.silent = set()               # cameras whose images stop
        self.unresolved = set()           # cells answered below vlm_min_conf

    def _answer(self, req):
        self.requests.append(req)
        cell = (req.cell_x, req.cell_y)
        scene, objs, haz, person = SCENES.get(cell, ('none', [], [], False))
        conf = 0.3 if cell in self.unresolved else 0.9
        self.results.publish(SceneResult(
            request_id=req.request_id, backend='course',
            cell_x=cell[0], cell_y=cell[1], success=True,
            scene_type=scene, object_labels=objs, hazard_labels=haz,
            printed_person_visible=person, confidence=conf))

    def optical_frames(self):
        """Publish static base_link -> front and right optical frames."""
        self.static = StaticTransformBroadcaster(self.probe)
        out = []
        for frame, xyz, quat in (
                ('camera_color_optical_frame', (0.25, 0.0, 0.1),
                 (0.5, -0.5, 0.5, -0.5)),             # looks along +x
                ('cam_right_optical_frame', (0.0, -0.1, 0.3),
                 (0.0, 0.70710678, -0.70710678, 0.0))):   # along -y
            tf = TransformStamped()
            tf.header.frame_id = 'base_link'
            tf.child_frame_id = frame
            t = tf.transform
            t.translation.x, t.translation.y, t.translation.z = xyz
            (t.rotation.x, t.rotation.y, t.rotation.z,
             t.rotation.w) = quat
            out.append(tf)
        self.static.sendTransform(out)

    def pose(self, x, y, yaw=0.0, pitch=0.0):
        # Stamped with the node clock, as TF is on the robot.
        self.t = time.time()
        tf = TransformStamped()
        tf.header.frame_id = 'arena'
        tf.child_frame_id = 'base_link'
        tf.header.stamp.sec = int(self.t)
        tf.header.stamp.nanosec = int((self.t % 1) * 1e9)
        tf.transform.translation.x, tf.transform.translation.y = x, y
        # yaw, then pitch about the body's y axis
        cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
        cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
        r = tf.transform.rotation
        r.x, r.y, r.z, r.w = -sy * sp, cy * sp, sy * cp, cy * cp
        self.tf_pub.publish(TFMessage(transforms=[tf]))
        for cam, pub in self.images.items():
            if cam in self.silent:
                continue
            img = Image(height=48, width=64, encoding='mono8', step=64,
                        data=bytes(range(64)) * 48)
            img.header.stamp = tf.header.stamp
            pub.publish(img)
        time.sleep(0.21)                  # pose timer at 5 Hz

    def drive(self, waypoints, step=0.1, yaw=0.0):
        for (x0, y0), (x1, y1) in zip(waypoints, waypoints[1:]):
            n = max(1, int(max(abs(x1 - x0), abs(y1 - y0)) / step))
            for i in range(n + 1):
                self.pose(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n,
                          yaw)

    def survivor(self, xy, frames=4, camera='left', cls='survivor',
                 valid=True, floor=None, score=0.8):
        for i in range(frames):
            arr = LocatedDetectionArray()
            t = self.t + 0.05 * i
            arr.header.stamp.sec = int(t)
            arr.header.stamp.nanosec = int((t % 1) * 1e9)
            d = LocatedDetection(camera=camera, class_name=cls, score=score,
                                 has_position=True, valid=valid)
            d.bbox.center.position.x, d.bbox.center.position.y = 300.0, 200.0
            d.bbox.size_x = d.bbox.size_y = 80.0
            d.position.x, d.position.y, d.position.z = xy[0], xy[1], 0.2
            d.camera_position.x, d.camera_position.y = xy[0] - 0.6, xy[1]
            if floor is not None:
                d.has_floor_position = True
                d.floor_position.x, d.floor_position.y = floor
            arr.detections.append(d)
            self.located.publish(arr)
            time.sleep(0.05)

    def scene_box(self, xy, cls, t, camera='front', valid=True):
        arr = LocatedDetectionArray()
        arr.header.stamp.sec = int(t)
        arr.header.stamp.nanosec = int((t % 1) * 1e9)
        d = LocatedDetection(camera=camera, class_name=cls, score=1.0,
                             has_position=True, valid=valid, range_m=1.0)
        d.position.x, d.position.y, d.position.z = xy[0], xy[1], 0.2
        d.camera_position.x, d.camera_position.y = xy[0] - 1.0, xy[1]
        arr.detections.append(d)
        self.located.publish(arr)
        time.sleep(0.02)

    def by_task(self):
        out = {}
        for s in self.subs:
            out.setdefault(s.task_id, []).append(s)
        return out

    def close(self):
        self.ex.shutdown()
        for n in (self.reporter, self.scoring, self.probe):
            n.destroy_node()


def wait(cond, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return cond()


@pytest.fixture
def make():
    rclpy.init()
    made = []

    def build(**changes):
        made.append(Rig(**changes))
        return made[-1]
    yield build
    for r in made:
        r.close()
    rclpy.shutdown()


@pytest.fixture
def rig(make):
    return make()


def test_mission_sequence(rig):
    """Queries, votes, submissions, FINISHING, dry_run statuses."""
    r = rig
    # Walk through cells (0,0) -> (1,0) -> (2,0) -> (3,0) along y = 0.
    # The QR code beside the kitchen survivor is read from the start cell,
    # so M03 and M05 are told apart before either survivor is seen.
    r.drive([(-0.2, 0.0), (0.3, 0.0)])
    r.qr.publish(QrDecode(camera='left', text='Please help me.'))
    r.survivor((1.3, 0.45), frames=2, cls='qr:Please help me.')
    r.drive([(0.3, 0.0), (1.02, 0.0)])
    r.survivor((1.4, 0.3))                          # print in the kitchen
    r.drive([(1.02, 0.0), (2.04, 0.0)])
    r.survivor((2.4, -0.3))                         # print in the market
    r.drive([(2.04, 0.0), (3.06, 0.0), (3.5, 0.0)])
    assert wait(lambda: {(q.cell_x, q.cell_y) for q in r.requests} >=
                {(1, 0), (2, 0), (3, 0)})
    assert all(q.image.format == 'jpeg' and q.cameras for q in r.requests)
    assert wait(lambda: set(r.by_task()) >= {'M01', 'M02', 'M03', 'M04',
                                             'M05'})
    subs = r.by_task()
    assert (subs['M01'][-1].scene_type, subs['M01'][-1].label) == \
        ('clinic', 'hand_tools')
    assert (subs['M01'][-1].pos_x, subs['M01'][-1].pos_y) == \
        pytest.approx((3.06, 0.0))
    assert subs['M02'][-1].label == 'high_voltage'
    assert (subs['M03'][-1].scene_type, subs['M03'][-1].pos_x) == \
        ('kitchen', pytest.approx(1.02))
    assert subs['M04'][-1].message == 'Please help me.'
    assert (subs['M05'][-1].scene_type, subs['M05'][-1].pos_x) == \
        ('market', pytest.approx(2.04))
    assert wait(lambda: all(r.reports.get(t) and r.reports[t].status ==
                            Report.STATUS_DRY_RUN for t in subs))
    # No repeats: one submission per task.
    assert all(len(v) == 1 for v in r.by_task().values())


def test_no_query_during_on_stairs(rig):
    r = rig
    r.state.publish(MissionState(state=MissionState.STATE_ON_STAIRS))
    time.sleep(0.3)
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.5, 0.0)])
    time.sleep(0.5)
    assert r.requests == []
    r.state.publish(MissionState(state=MissionState.STATE_EXPLORING))
    time.sleep(0.3)
    r.drive([(1.5, 0.0), (2.04, 0.0), (2.5, 0.0)])
    assert wait(lambda: any((q.cell_x, q.cell_y) == (2, 0)
                            for q in r.requests))


def test_no_query_sent_in_on_stairs_with_earlier_frames(rig):
    """A closest-approach query whose frames predate ON_STAIRS is not sent."""
    r = rig
    # Pass (1, 0) 0.32 m from its centre (no centre query), stop there.
    r.drive([(-0.2, 0.32), (1.02, 0.32)])
    time.sleep(0.3)
    r.state.publish(MissionState(state=MissionState.STATE_ON_STAIRS))
    time.sleep(0.3)
    # Leaving the cell ends the pass: its closest approach is before the
    # stairs, but the query would go out during them (spec 10.8).
    r.drive([(1.02, 0.32), (1.02, 0.9)])
    time.sleep(0.5)
    assert not any((q.cell_x, q.cell_y) == (1, 0) for q in r.requests)


def test_finishing_submits_remaining(make):
    """A weak candidate (0.5) is submitted only on FINISHING."""
    r = make(w_course=0.5, scene_min_score=0.5)
    r.results.publish(SceneResult(
        request_id=99, backend='course', cell_x=7, cell_y=7, success=True,
        scene_type='clinic', object_labels=[], hazard_labels=[],
        printed_person_visible=True, confidence=0.9))
    time.sleep(0.8)
    assert r.subs == []                  # 0.5 < submit_threshold 1.0
    r.state.publish(MissionState(state=MissionState.STATE_FINISHING))
    assert wait(lambda: 'M05' in r.by_task())
    s = r.by_task()['M05'][0]
    assert s.scene_type == 'clinic'
    assert (s.pos_x, s.pos_y) == pytest.approx((7.14, 7.14))
    assert 'M03' not in r.by_task()      # no kitchen at all


def test_launch_align_submits_remaining(make):
    """LAUNCH_ALIGN without FINISHING (manual entry) also flushes (SPEC 7.3)."""
    r = make(w_course=0.5, scene_min_score=0.5)
    r.results.publish(SceneResult(
        request_id=98, backend='course', cell_x=7, cell_y=7, success=True,
        scene_type='clinic', object_labels=[], hazard_labels=[],
        printed_person_visible=True, confidence=0.9))
    time.sleep(0.8)
    assert r.subs == []
    r.state.publish(MissionState(state=MissionState.STATE_MANUAL))
    time.sleep(0.3)
    assert r.subs == []
    r.state.publish(MissionState(state=MissionState.STATE_LAUNCH_ALIGN))
    assert wait(lambda: 'M05' in r.by_task())
    assert r.by_task()['M05'][0].scene_type == 'clinic'


def test_finish_service_submits_remaining(make):
    """The operator's finish service flushes in any mission state, once."""
    r = make(w_course=0.5, scene_min_score=0.5)
    r.results.publish(SceneResult(
        request_id=97, backend='course', cell_x=7, cell_y=7, success=True,
        scene_type='clinic', object_labels=[], hazard_labels=[],
        printed_person_visible=True, confidence=0.9))
    r.state.publish(MissionState(state=MissionState.STATE_MANUAL))
    time.sleep(0.8)
    assert r.subs == []
    cli = r.probe.create_client(Trigger, '/perception/finish')
    assert cli.wait_for_service(timeout_sec=5.0)
    first = cli.call_async(Trigger.Request())
    assert wait(first.done)
    assert first.result().success
    assert first.result().message == 'final submissions made'
    assert wait(lambda: 'M05' in r.by_task())
    assert r.by_task()['M05'][0].scene_type == 'clinic'
    again = cli.call_async(Trigger.Request())
    assert wait(again.done)
    assert again.result().success
    assert again.result().message == 'final submissions already made'


def test_hint_with_stable_id(rig):
    r = rig
    r.drive([(-0.2, 0.0), (0.0, 0.0)])
    r.survivor((2.1, 0.0), frames=6, camera='front', cls='stairs',
               floor=(1.7, 0.0))
    assert wait(lambda: r.hints)
    ids = {h.hint_id for h in r.hints}
    assert len(ids) == 1
    h = r.hints[0]
    assert h.kind == Hint.KIND_STAIRS and (h.near_cell_x, h.near_cell_y) \
        == (2, 0)


def test_second_view_requested_and_cancelled(rig):
    r = rig
    SCENES[(1, 1)] = ('none', [], [], False)
    # A survivor placed in (1, 0) while the robot passes it, but the VLM
    # answers are scripted to be unresolved (low confidence).
    r.drive([(-0.2, 0.0), (0.0, 0.0)])
    r.results.publish(SceneResult(
        request_id=500, backend='course', cell_x=4, cell_y=4, success=True,
        scene_type='kitchen', object_labels=['food'], hazard_labels=[],
        printed_person_visible=False, confidence=0.3))
    r.survivor((4.1, 4.0))
    r.drive([(0.0, 0.0), (1.02, 0.0), (1.6, 0.0)])
    assert wait(lambda: any(a.type == AttentionRequest.TYPE_SECOND_VIEW
                            and (a.cell_x, a.cell_y) == (4, 4)
                            for a in r.att))
    req = next(a for a in r.att if (a.cell_x, a.cell_y) == (4, 4))
    r.results.publish(SceneResult(
        request_id=501, backend='course', cell_x=4, cell_y=4, success=True,
        scene_type='kitchen', object_labels=[], hazard_labels=[],
        printed_person_visible=False, confidence=0.9))
    assert wait(lambda: any(a.cancel and a.request_id == req.request_id
                            for a in r.att))


def test_detection_loss_alert_and_recovery(rig):
    r = rig
    r.dets['left'].publish(Detection2DArray())
    time.sleep(1.6)
    assert wait(lambda: any('left stopped' in a for a in r.alerts), 3.0)
    r.dets['left'].publish(Detection2DArray())
    assert wait(lambda: any('left resumed' in a for a in r.alerts), 3.0)
    assert sum('left stopped' in a for a in r.alerts) == 1


def test_camera_that_never_starts_raises_an_alert(make):
    r = make(detections_startup_s=1.0)
    r.dets['left'].publish(Detection2DArray())
    r.dets['front'].publish(Detection2DArray())
    assert wait(lambda: any('no detections from right since start' in a
                            for a in r.alerts), 4.0)
    assert not any('from left since start' in a for a in r.alerts)
    r.dets['right'].publish(Detection2DArray())
    assert wait(lambda: any('right resumed' in a for a in r.alerts), 3.0)


def test_one_pass_resolves_only_at_finishing_with_two_queries(make):
    r = make(scene_min_requests=2, provisional_submissions=False)
    r.drive([(2.5, 0.0), (3.06, 0.0), (3.6, 0.0)])        # one pass of the clinic
    assert wait(lambda: any((q.cell_x, q.cell_y) == (3, 0)
                            for q in r.requests))
    time.sleep(1.0)
    assert 'M01' not in r.by_task()                    # one query only
    r.state.publish(MissionState(state=MissionState.STATE_FINISHING))
    assert wait(lambda: 'M01' in r.by_task())
    assert r.by_task()['M01'][-1].scene_type == 'clinic'


def test_one_query_submitted_provisionally_before_finishing(make):
    r = make(scene_min_requests=2)
    r.drive([(2.5, 0.0), (3.06, 0.0), (3.6, 0.0)])        # one pass of the clinic
    assert wait(lambda: 'M01' in r.by_task())
    assert r.by_task()['M01'][-1].scene_type == 'clinic'


def test_run_deadline_flushes_without_finishing(make):
    r = make(run_deadline_s=1.5, w_course=0.5, scene_min_score=0.5)
    r.results.publish(SceneResult(
        request_id=99, backend='course', cell_x=7, cell_y=7, success=True,
        scene_type='clinic', object_labels=[], hazard_labels=[],
        printed_person_visible=True, confidence=0.9))
    time.sleep(2.5)
    assert r.subs == []                  # mission not started: no clock
    r.state.publish(MissionState(state=MissionState.STATE_EXPLORING))
    assert wait(lambda: 'M05' in r.by_task(), 5.0)
    assert (r.by_task()['M05'][0].pos_x, r.by_task()['M05'][0].pos_y) \
        == pytest.approx((7.14, 7.14))


def test_pose_jump_pauses_queries_then_resumes(make):
    r = make(pose_hold_s=1.5)
    r.drive([(-0.2, 0.0), (0.4, 0.0)])
    r.pose(30.0, 0.0)                                  # SLAM failure
    assert wait(lambda: any('pose jumped' in a for a in r.alerts), 3.0)
    r.drive([(30.0, 0.0), (30.5, 0.0)])                # still within the hold
    r.survivor((30.5, 0.5))
    assert not any(q.cell_x > 20 for q in r.requests)
    r.drive([(30.5, 0.0), (31.5, 0.0)])                # steady for 1.5 s
    assert wait(lambda: any('pose steady' in a for a in r.alerts), 4.0)
    r.drive([(31.5, 0.0), (32.64, 0.0), (33.2, 0.0)])
    assert wait(lambda: any((q.cell_x, q.cell_y) == (32, 0)
                            for q in r.requests))


def _blind(r):
    return [a for a in r.att if 'camera lost' in a.reason]


def test_lost_side_camera_asks_for_its_side_then_cancels(make):
    """10.7: a lost right camera asks for the right wall; a view covers it."""
    r = make(detections_startup_s=1.0, blind_view_cameras=['right'])
    r.optical_frames()
    r.silent = {'right'}
    r.unresolved = {(1, 0)}             # the cell stays queryable
    assert wait(lambda: any('no detections from right' in a
                            for a in r.alerts), 4.0)
    # Pass 1 along +x through (1, 0): the right camera would look at -y.
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.8, 0.0)])
    assert wait(lambda: any((a.cell_x, a.cell_y) == (1, 0)
                            for a in _blind(r)), 4.0)
    req = next(a for a in _blind(r) if (a.cell_x, a.cell_y) == (1, 0))
    assert req.type == AttentionRequest.TYPE_SECOND_VIEW and not req.cancel
    assert req.has_point
    # On the right wall of (1, 0), level with the query position (the
    # query fires within query_centre_radius_m of the centre).
    assert req.point.y == pytest.approx(-0.51, abs=0.01)
    assert abs(req.point.x - 1.02) <= 0.26
    assert all(q.cameras and 'right' not in q.cameras for q in r.requests)
    # Back to the start through the next row, then pass 2 along +x facing
    # -y: at the query the front camera has the point in view.
    r.drive([(1.8, 0.0), (1.8, 1.02), (-0.2, 1.02), (-0.2, 0.0)], step=0.2)
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.8, 0.0)], yaw=-math.pi / 2)
    assert wait(lambda: any(a.cancel and a.request_id == req.request_id
                            for a in r.att), 4.0)
    # Satisfied once: no new request for that side of the cell.
    assert len([a for a in _blind(r) if not a.cancel
                and (a.cell_x, a.cell_y) == (1, 0)]) == 1


def test_lost_camera_view_not_covered_keeps_the_request(make):
    """A second pass facing +x again does not see the right wall."""
    r = make(detections_startup_s=1.0, blind_view_cameras=['right'])
    r.optical_frames()
    r.silent = {'right'}
    r.unresolved = {(1, 0)}
    assert wait(lambda: any('no detections from right' in a
                            for a in r.alerts), 4.0)
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.8, 0.0)])
    assert wait(lambda: any((a.cell_x, a.cell_y) == (1, 0)
                            for a in _blind(r)), 4.0)
    r.drive([(1.8, 0.0), (1.02, 0.0), (-0.2, 0.0)])
    time.sleep(1.0)
    assert not any(a.cancel for a in _blind(r)
                   if (a.cell_x, a.cell_y) == (1, 0))
    assert sum(len(q.cameras) > 0 for q in r.requests
               if (q.cell_x, q.cell_y) == (1, 0)) == 2


def _lost_right(make, **changes):
    r = make(detections_startup_s=1.0, blind_view_cameras=['right'],
             **changes)
    r.optical_frames()
    r.silent = {'right'}
    r.unresolved = {(1, 0)}             # query answers do not count
    assert wait(lambda: any('no detections from right' in a
                            for a in r.alerts), 4.0)
    return r


def _clinic(r, request_id):
    r.results.publish(SceneResult(
        request_id=request_id, backend='course', cell_x=1, cell_y=0,
        success=True, scene_type='clinic', object_labels=[],
        hazard_labels=[], printed_person_visible=False, confidence=0.9))


def test_known_scene_cancels_the_lost_camera_request(make):
    """run2 2026-11-25: a scene named after the request cancels it."""
    r = _lost_right(make, scene_min_requests=2)
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.8, 0.0)])
    assert wait(lambda: any((a.cell_x, a.cell_y) == (1, 0)
                            for a in _blind(r)), 4.0)
    req = next(a for a in _blind(r) if (a.cell_x, a.cell_y) == (1, 0))
    _clinic(r, 900)
    assert wait(lambda: any(a.cancel and a.request_id == req.request_id
                            for a in r.att), 4.0)
    with r.reporter._lock:
        assert r.reporter._cmap.resolved((1, 0)) is None   # known, not resolved


def test_no_lost_camera_request_for_a_cell_with_a_known_scene(make):
    r = _lost_right(make, scene_min_requests=2)        # known, not resolved
    _clinic(r, 900)
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.8, 0.0)])
    assert wait(lambda: any((q.cell_x, q.cell_y) == (1, 0)
                            for q in r.requests))      # still queried
    time.sleep(0.5)
    assert not any((a.cell_x, a.cell_y) == (1, 0) for a in _blind(r))


def test_lost_camera_request_kept_with_blind_view_until_scene_off(make):
    r = _lost_right(make, blind_view_until_scene=False)
    _clinic(r, 900)
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.8, 0.0)])
    assert wait(lambda: any((a.cell_x, a.cell_y) == (1, 0)
                            for a in _blind(r)), 4.0)
    _clinic(r, 901)
    time.sleep(0.5)
    assert not any(a.cancel for a in _blind(r))


def test_no_blind_request_while_cameras_send(make):
    r = make(blind_view_cameras=['right'])
    r.optical_frames()
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.8, 0.0)])
    assert wait(lambda: any((q.cell_x, q.cell_y) == (1, 0)
                            for q in r.requests))
    time.sleep(0.5)
    assert _blind(r) == []


def test_scene_boxes_decide_scenes_and_items(make):
    """10.9: a box scene goes to the cell it is in, each scene once."""
    r = make(scene_source='boxes', box_min_frames=2, box_confirm_frames=4)
    time.sleep(0.3)
    # A neighbour leads first, then the true cell overtakes it.
    for i in range(2):
        r.scene_box((3.06, 1.02), 'vlm:scene_prop:clinic', 10 + i)
    for i in range(4):
        r.scene_box((3.06, 0.0), 'vlm:hand_tools:clinic', 20 + i)
    r.scene_box((3.06, 0.0), 'vlm:scene_prop:clinic', 30, valid=False)
    assert wait(lambda: 'M01' in r.by_task())
    s = r.by_task()['M01'][-1]
    assert s.scene_type == 'clinic' and s.label == 'hand_tools'
    assert (s.pos_x, s.pos_y) == pytest.approx((3.06, 0.0))
    # Submitted provisionally, confirmed at box_confirm_frames votes.
    assert wait(lambda: r.reporter._book.submitted['M01'].confirmed)
    with r.reporter._lock:
        assert r.reporter._cmap.assignment() == {(3, 0): 'clinic'}


def test_cell_map_shows_leading_scenes_from_finishing(make):
    """10.9: a leading box scene below confirmation shows only at FINISHING."""
    r = make(scene_source='boxes', box_min_frames=2, box_confirm_frames=10)
    maps = []
    r.probe.create_subscription(
        MarkerArray, r.reporter._params['cell_map_topic'], maps.append,
        INTERNAL)
    time.sleep(0.3)

    def shown():
        if not maps:
            return None
        for m in maps[-1].markers:
            if m.ns == 'cells' and round(m.pose.position.x / 1.02) == 3 \
                    and round(m.pose.position.y / 1.02) == 0:
                return m.text.split()[0]
        return None
    for i in range(3):
        r.scene_box((3.06, 0.0), 'vlm:scene_prop:clinic', 40 + i)
    assert wait(lambda: shown() == '?')
    r.state.publish(MissionState(state=MissionState.STATE_FINISHING))
    assert wait(lambda: shown() == 'clinic')


def test_scene_box_requests_per_camera_at_the_rate(make):
    r = make(scene_box_requests_topic='/perception/scene_box_requests',
             scene_box_rate_hz=2.0, scene_box_cameras=['front', 'left'])
    got = []
    r.probe.create_subscription(SceneBoxRequest,
                                '/perception/scene_box_requests',
                                got.append, INTERNAL)
    time.sleep(0.3)
    t0 = time.monotonic()
    for _ in range(10):
        r.pose(0.0, 0.0)
    span = time.monotonic() - t0
    time.sleep(0.4)
    cams = [m.camera for m in got]
    assert set(cams) == {'front', 'left'}
    for cam in ('front', 'left'):
        n = cams.count(cam)
        assert 1 <= n <= int(span * 2.0) + 2
    m = got[0]
    assert (m.box_width, m.box_height) == (64, 48)   # no camera_info: image
    assert m.image.format == 'jpeg' and len(m.image.data) > 0


def test_scene_box_requests_skip_a_tilted_body(make):
    """No box request from a frame with the body tilted (2026-11-27)."""
    r = make(scene_box_requests_topic='/perception/scene_box_requests',
             scene_box_rate_hz=2.0, scene_box_cameras=['front'],
             tilt_frame='arena', scene_box_max_tilt_deg=5.0)
    got = []
    r.probe.create_subscription(SceneBoxRequest,
                                '/perception/scene_box_requests',
                                got.append, INTERNAL)
    time.sleep(0.3)
    for _ in range(8):
        r.pose(0.0, 0.0, pitch=math.radians(30.0))
    time.sleep(0.4)
    assert got == []
    for _ in range(8):
        r.pose(0.0, 0.0, pitch=math.radians(3.0))
    time.sleep(0.4)
    assert got and all(m.camera == 'front' for m in got)


def test_survivor_cell_gets_a_targeted_request_from_its_best_view(make):
    """Plan P9b T3: the right camera faces the survivor's cell; one request."""
    r = make(scene_box_requests_topic='/perception/scene_box_requests',
             scene_box_rate_hz=0.01, scene_box_cameras=['front'])
    r.optical_frames()
    got = []
    r.probe.create_subscription(SceneBoxRequest,
                                '/perception/scene_box_requests',
                                got.append, INTERNAL)
    time.sleep(0.3)
    for _ in range(6):
        r.pose(0.0, 0.0)
    for _ in range(3):                    # seen by the front camera
        r.survivor((0.0, -2.04), frames=4, camera='front')
        r.pose(0.0, 0.0)
    time.sleep(0.5)
    targeted = [m for m in got if m.priority == 1]
    assert len(targeted) == 1 and targeted[0].camera == 'right'


# Reporting gate (spec 10.10) ----------------------------------------------

def _now_stamp(t=None):
    t = time.time() if t is None else t
    h = Header()
    h.stamp.sec, h.stamp.nanosec = int(t), int((t % 1) * 1e9)
    return h


def _result(cell, scene, person=True, t=None):
    return SceneResult(
        header=_now_stamp(t), request_id=90, backend='course',
        cell_x=cell[0], cell_y=cell[1], success=True, scene_type=scene,
        object_labels=[], hazard_labels=[], printed_person_visible=person,
        confidence=0.9)


def _call(r, srv, name, req):
    cli = r.probe.create_client(srv, name)
    assert cli.wait_for_service(timeout_sec=5.0)
    fut = cli.call_async(req)
    assert wait(fut.done)
    return fut.result()


def test_nothing_collected_or_queried_before_go(make):
    """Before GO: no queries, no votes; after GO both."""
    r = make(report_before_start=False, w_course=0.5, scene_min_score=0.5)
    assert wait(lambda: r.reporting and r.reporting[-1] == 'waiting for GO')
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.5, 0.0)])
    r.results.publish(_result((6, 6), 'kitchen'))
    time.sleep(0.5)
    assert r.requests == []
    r.start.publish(_now_stamp())
    assert wait(lambda: r.reporting[-1] == 'on')
    assert any('reporting on (mission start (GO))' in a for a in r.alerts)
    r.drive([(1.5, 0.0), (2.04, 0.0), (2.5, 0.0)])
    assert wait(lambda: (2, 0) in {(q.cell_x, q.cell_y) for q in r.requests})
    assert (1, 0) not in {(q.cell_x, q.cell_y) for q in r.requests}
    r.results.publish(_result((7, 7), 'clinic'))
    time.sleep(0.3)
    assert _call(r, Trigger, '/perception/finish', Trigger.Request()).success
    assert wait(lambda: 'M05' in r.by_task())
    assert all(s.scene_type != 'kitchen' for s in r.subs)
    assert (r.by_task()['M05'][0].pos_x, r.by_task()['M05'][0].pos_y) \
        == pytest.approx((7.14, 7.14))


def test_operator_off_drops_the_carry_then_on_resumes(make):
    """OFF drops evidence; after ON, frames from the carry still do not count."""
    r = make(report_before_start=False, w_course=0.5, scene_min_score=0.5)
    r.start.publish(_now_stamp())
    assert wait(lambda: r.reporting and r.reporting[-1] == 'on')
    off = _call(r, SetBool, '/perception/set_reporting',
                SetBool.Request(data=False))
    assert off.success and off.message == 'reporting off (operator)'
    assert wait(lambda: r.reporting[-1] == 'off (operator)')
    r.results.publish(_result((6, 6), 'kitchen'))       # the carriers
    carry_t = time.time()
    r.drive([(-0.2, 0.0), (1.02, 0.0), (1.5, 0.0)])
    assert r.requests == []
    time.sleep(0.1)
    on = _call(r, SetBool, '/perception/set_reporting',
               SetBool.Request(data=True))
    assert on.success and on.message == 'reporting on'
    r.results.publish(_result((5, 5), 'kitchen', t=carry_t))   # late
    r.results.publish(_result((7, 7), 'clinic'))
    time.sleep(0.3)
    assert _call(r, Trigger, '/perception/finish', Trigger.Request()).success
    assert wait(lambda: 'M05' in r.by_task())
    assert all(s.scene_type != 'kitchen' for s in r.subs)
    assert (r.by_task()['M05'][0].pos_x, r.by_task()['M05'][0].pos_y) \
        == pytest.approx((7.14, 7.14))


def test_autonomous_state_starts_reporting_manual_does_not(make):
    """Fallback for a lost start message: EXPLORING opens, MANUAL does not."""
    r = make(report_before_start=False)
    for state in (MissionState.STATE_PAUSED, MissionState.STATE_MANUAL):
        r.state.publish(MissionState(state=state))
        time.sleep(0.3)
        assert r.reporting[-1] == 'waiting for GO'
    r.state.publish(MissionState(state=MissionState.STATE_EXPLORING))
    assert wait(lambda: r.reporting[-1] == 'on')


def test_operator_on_before_go_for_a_run_driven_by_hand(make):
    r = make(report_before_start=False)
    on = _call(r, SetBool, '/perception/set_reporting',
               SetBool.Request(data=True))
    assert on.success
    assert wait(lambda: r.reporting and r.reporting[-1] == 'on')
