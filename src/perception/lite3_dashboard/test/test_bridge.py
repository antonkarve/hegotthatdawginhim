"""
D-A4 (stage 1 part): the ROS bridge fills the model and publishes nothing.

Runs on an isolated domain with ROS_LOCALHOST_ONLY=1, publishing perception's
contract samples and fake mission_nav and launch_seq messages.
"""

import glob
import math
import os
import random
import time

os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))

from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
from lite3_interfaces.msg import (AttentionRequest, Hint, LaunchStatus,  # noqa: E402
                                  MissionState, Report)
from lite3_perception_interfaces.msg import (LocatedDetection,  # noqa: E402
                                             LocatedDetectionArray, QrDecode,
                                             SceneRequest, SceneResult)
from nav_msgs.msg import OccupancyGrid, Path  # noqa: E402
from lite3_perception_interfaces.msg import TaskStatus  # noqa: E402
from rcl_interfaces.msg import Log  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,  # noqa: E402
                       ReliabilityPolicy)
from rosidl_runtime_py.set_message import set_message_fields  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import (Float64MultiArray, Header, Int32MultiArray,  # noqa: E402
                          String)
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402
import pytest  # noqa: E402
import yaml  # noqa: E402

from lite3_dashboard.core.arena import ArenaState  # noqa: E402
from lite3_dashboard.core.media import (CameraFeed, ScenesAndQr,  # noqa: E402
                                        SurvivorLog, TopicStats)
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


def _tf(parent, child, x, y, qz=0.0, qw=1.0):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y = x, y
    t.transform.rotation.z, t.transform.rotation.w = qz, qw
    return t


def test_bridge_fills_arena(cfg):
    """D-A4 complete: map, pose, hints, attention, mission_nav lists, markers."""
    rclpy.init()
    model = RunModel()
    arena = ArenaState(1.02)
    pub = rclpy.create_node('fake_robot_arena')
    StaticTransformBroadcaster(pub).sendTransform([
        # map is 0.5 m behind the arena origin, yawed 90 deg.
        _tf('arena', 'map', -0.5, 0.0, qz=0.70710678, qw=0.70710678),
        _tf('map', 'base_footprint', 1.0, 0.0)])
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 4, 2, 0.5
    grid.data = [0, 0, 100, -1, 0, 0, 0, 0]
    latched = _latched(1)
    pub.create_publisher(OccupancyGrid, '/map', latched).publish(grid)
    pub.create_publisher(Int32MultiArray, '/mission_nav/stairs_cells',
                         latched).publish(Int32MultiArray(data=[3, 0]))
    pub.create_publisher(Int32MultiArray, '/mission_nav/terrain_cells',
                         latched).publish(Int32MultiArray(data=[4, 0, 4, 1]))
    pub.create_publisher(Int32MultiArray, '/mission_nav/curtain_sides',
                         latched).publish(Int32MultiArray(data=[2, 0, 2, -1]))
    pub.create_publisher(Float64MultiArray, '/mission_nav/final_boundary',
                         latched).publish(Float64MultiArray(data=[5., 0., 6., 0., 5.4, 0.]))
    p_attn = pub.create_publisher(AttentionRequest, '/perception/attention', _latched(20))
    for name in ('approach_qr_kitchen', 'second_view_workshop',
                 'second_view_workshop_cancel'):
        p_attn.publish(_sample(os.path.join(SAMPLES, 'attention', name + '.yaml'),
                               AttentionRequest))
    p_hint = pub.create_publisher(Hint, '/perception/hints', 10)
    p_cells = pub.create_publisher(MarkerArray, '/perception/debug/cell_map', 10)
    p_expl = pub.create_publisher(MarkerArray, '/mission_nav/exploration/markers', 10)
    p_res = pub.create_publisher(SceneResult, '/perception/scene_results', 10)
    p_loc = pub.create_publisher(LocatedDetectionArray, '/perception/located', 10)
    p_plan = pub.create_publisher(Path, '/plan', 10)

    ros = RosThread(model, cfg['topics'], 30, arena, cfg['frames'], 0.1)
    ros.start()
    try:
        for p in (p_hint, p_cells, p_expl, p_res, p_loc, p_plan):
            assert _wait(lambda p=p: p.get_subscription_count() >= 1), p.topic_name
        for path in sorted(glob.glob(os.path.join(SAMPLES, 'hints', '*.yaml'))):
            p_hint.publish(_sample(path, Hint))
        text = Marker(ns='cells', id=0, type=Marker.TEXT_VIEW_FACING, text='kitchen [food]')
        text.header.frame_id = 'arena'
        text.pose.position.x = 2.04
        p_cells.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL), text]))
        cube = Marker(ns='cells', id=0, type=Marker.CUBE_LIST)
        cube.header.frame_id = 'arena'
        p_expl.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL), cube]))
        p_res.publish(SceneResult(backend='course', cell_x=2, cell_y=0, success=True,
                                  scene_type='kitchen', confidence=0.7))
        det = LocatedDetection(camera='front', class_name='qr_code', score=0.6,
                               has_position=True, valid=True)
        det.position.x, det.position.y = 2.1, 0.4
        p_loc.publish(LocatedDetectionArray(detections=[det]))
        plan = Path()
        plan.header.frame_id = 'map'
        plan.poses = [PoseStamped(), PoseStamped()]
        plan.poses[1].pose.position.x = 1.0
        p_plan.publish(plan)

        def complete():
            s = arena.snapshot()
            return (s.map is not None and s.robot is not None and len(s.hints) == 4
                    and s.cell_texts and s.markers and len(s.path) == 2
                    and 'map' in s.frames and s.final_boundary is not None)
        assert _wait(complete)
        s = arena.snapshot()
        # Robot: 1 m along map x, which points along arena +y, from (-0.5, 0).
        assert s.robot_frame == 'base_footprint'
        assert s.robot[0] == pytest.approx(-0.5, abs=1e-6)
        assert s.robot[1] == pytest.approx(1.0, abs=1e-6)
        assert s.robot[2] == pytest.approx(math.pi / 2, abs=1e-6)
        assert s.frames['map'][0] == pytest.approx(-0.5)
        assert s.map.width == 4 and s.map.image[0, 2] == 0 and s.map.image[0, 3] == 200
        assert {h.hint_id for h in s.hints} == {1, 2, 3, 4}
        stairs = next(h for h in s.hints if h.hint_id == 2)
        assert stairs.kind_name == 'stairs' and stairs.count == 2
        # The SECOND_VIEW request was cancelled; the APPROACH stays.
        assert [(a.request_id, a.type_name) for a in s.attention] == [(2, 'APPROACH')]
        assert s.attention[0].point == pytest.approx((2.1, 0.5))
        assert s.stairs_cells == [(3, 0)] and s.terrain_cells == [(4, 0), (4, 1)]
        assert s.curtain_sides == [((2, 0), (2, -1))]
        assert s.final_boundary[0] == (5, 0)
        assert s.cell_texts == {(2, 0): 'kitchen [food]'}
        detail = '\n'.join(arena.cell_detail((2, 0), [], time.time()))
        assert 'course: kitchen' in detail and 'front qr_code 0.60' in detail
        pubs = ros.node.get_publisher_names_and_types_by_node('lite3_dashboard', '/')
        assert [name for name, _ in pubs] == ['/parameter_events']
    finally:
        ros.stop()
        pub.destroy_node()


def test_bridge_stage3(cfg):
    """Camera subscription only while selected; scenes, QR and statistics."""
    rclpy.init()
    feed, scenes, stats = CameraFeed(), ScenesAndQr(stray_qr=['J']), TopicStats()
    pub = rclpy.create_node('fake_detector')
    cams = {c: pub.create_publisher(CompressedImage,
                                    f'/perception/debug/{c}/image/compressed', 1)
            for c in ('front', 'left')}
    cams['launch'] = pub.create_publisher(
        CompressedImage, '/launch_seq/debug/image/compressed', qos_profile_sensor_data)
    p_req = pub.create_publisher(SceneRequest, '/perception/scene_requests', 10)
    p_res = pub.create_publisher(SceneResult, '/perception/scene_results', 10)
    p_qr = pub.create_publisher(QrDecode, '/perception/qr', 10)
    ros = RosThread(RunModel(), cfg['topics'], 30, ArenaState(1.02), cfg['frames'], 0.1,
                    feed=feed, scenes=scenes, stats=stats,
                    camera_topic=cfg['camera']['topic'],
                    camera_topics=cfg['camera']['topics'])
    ros.start()
    try:
        for p in (p_req, p_res, p_qr):
            assert _wait(lambda p=p: p.get_subscription_count() >= 1), p.topic_name
        # Off: no camera subscription at all, so the detector builds nothing.
        time.sleep(1.0)
        assert all(c.get_subscription_count() == 0 for c in cams.values())
        feed.select('front')
        assert _wait(lambda: cams['front'].get_subscription_count() == 1)
        assert cams['left'].get_subscription_count() == 0
        img = CompressedImage(format='jpeg', data=b'\xff\xd8' + b'0' * 1000)
        img.header.stamp.sec = 77
        assert _wait(lambda: (cams['front'].publish(img), feed.latest())[1] is not None)
        assert feed.latest().camera == 'front' and feed.latest().stamp_s == 77.0
        feed.select('left')
        assert _wait(lambda: cams['front'].get_subscription_count() == 0
                     and cams['left'].get_subscription_count() == 1)
        # launch_seq's debug image: its own topic, sensor-data QoS.
        feed.select('launch')
        assert _wait(lambda: cams['launch'].get_subscription_count() == 1
                     and cams['left'].get_subscription_count() == 0)
        assert _wait(lambda: (cams['launch'].publish(img), feed.latest())[1] is not None
                     and feed.latest().camera == 'launch')
        feed.select(None)
        assert _wait(lambda: all(c.get_subscription_count() == 0 for c in cams.values()))

        req = SceneRequest(request_id=3, cell_x=2, cell_y=0, cameras=['front', 'left'])
        req.image.data = b'mosaic'
        p_req.publish(req)
        assert _wait(lambda: scenes.queries())
        p_res.publish(SceneResult(request_id=3, backend='course', cell_x=2, cell_y=0,
                                  success=True, scene_type='kitchen'))
        assert _wait(lambda: scenes.queries()[0].results)
        q = scenes.queries()[0]
        assert q.cell == (2, 0) and q.jpeg == b'mosaic'
        assert q.results[0]['scene_type'] == 'kitchen'
        p_qr.publish(QrDecode(camera='left', text='J'))
        assert _wait(lambda: scenes.qr_log())
        assert scenes.qr_log()[0].stray
        rows = {r.topic: r for r in stats.rows(time.time())}
        assert rows['/perception/debug/front/image/compressed'].count >= 1
        assert rows['/perception/debug/front/image/compressed'].kb_s > 0
        assert rows['/perception/scene_requests'].count == 1
        assert rows['/mission/state'].count == 0
        pubs = ros.node.get_publisher_names_and_types_by_node('lite3_dashboard', '/')
        assert [name for name, _ in pubs] == ['/parameter_events']
    finally:
        ros.stop()
        pub.destroy_node()


def test_robot_falls_back_to_base_link(cfg):
    """Without base_footprint (no mission_nav), the pose comes from base_link."""
    rclpy.init()
    arena = ArenaState(1.02)
    pub = rclpy.create_node('fake_robot_no_footprint')
    StaticTransformBroadcaster(pub).sendTransform([
        _tf('arena', 'map', 0.0, 0.0), _tf('map', 'base_link', 2.0, 1.0)])
    ros = RosThread(RunModel(), cfg['topics'], 30, arena, cfg['frames'], 0.1)
    ros.start()
    try:
        assert _wait(lambda: arena.snapshot().robot is not None)
        s = arena.snapshot()
        assert s.robot_frame == 'base_link'
        assert s.robot[:2] == pytest.approx((2.0, 1.0))
    finally:
        ros.stop()
        pub.destroy_node()


def test_bridge_survivors(cfg):
    """Located survivors and VLM person answers reach the survivor log."""
    rclpy.init()
    survivors = SurvivorLog()
    pub = rclpy.create_node('fake_fusion')
    p_loc = pub.create_publisher(LocatedDetectionArray, '/perception/located', 10)
    p_res = pub.create_publisher(SceneResult, '/perception/scene_results', 10)
    ros = RosThread(RunModel(), cfg['topics'], 30, ArenaState(1.02), cfg['frames'], 0.1,
                    survivors=survivors)
    ros.start()
    try:
        for p in (p_loc, p_res):
            assert _wait(lambda p=p: p.get_subscription_count() >= 1), p.topic_name
        ok = LocatedDetection(camera='left', class_name='survivor', score=0.8,
                              has_position=True, valid=True)
        ok.position.x, ok.position.y = 3.0, 2.1
        bad = LocatedDetection(camera='right', class_name='survivor', score=0.5,
                               has_position=True, valid=False,
                               reject_reason='survivor top too high')
        bad.position.x, bad.position.y = 3.1, 2.0
        qr = LocatedDetection(camera='front', class_name='qr_code', has_position=True)
        p_loc.publish(LocatedDetectionArray(detections=[ok, bad, qr]))
        p_res.publish(SceneResult(request_id=1, backend='course', cell_x=0, cell_y=1,
                                  success=True, printed_person_visible=True))
        assert _wait(lambda: len(survivors.cells()) == 2)
        cells = {c.cell: c for c in survivors.cells()}
        assert cells[(3, 2)].detector_valid == 1 and cells[(3, 2)].detector_rejected == 1
        assert cells[(0, 1)].scene_yes == 1
        assert len(survivors.recent()) == 2              # the QR code is not logged
    finally:
        ros.stop()
        pub.destroy_node()
