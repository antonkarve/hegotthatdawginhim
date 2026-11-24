"""
P3 Q4: qr_reader_node with scripted frames, detections and mission state.

The node runs in this process; frames are mono8 Image messages on test
topics, stamped at 30 Hz of image time and published in real time, so the
stamp-gated scan rates can be measured. Codes are generated with
core/qr_sheet.py.
"""

import os
import threading
import time

import cv2
from ament_index_python.packages import get_package_share_directory
from lite3_interfaces.msg import MissionState
from lite3_perception.contract_qos import MISSION_STATE
from lite3_perception.core.qr_sheet import qr_modules, raster
from lite3_perception.internal_qos import INTERNAL
from lite3_perception.nodes.qr_reader_node import QrReaderNode
from lite3_perception_interfaces.msg import QrDecode
import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2D, Detection2DArray, ObjectHypothesisWithPose)
import yaml

SHARE = get_package_share_directory('lite3_perception')
FPS = 30.0
BIG = 'Second survivor is in the clinic.'
SMALL = 'Tiny code in the kitchen.'


def _flatten(d, prefix=''):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from _flatten(v, f'{prefix}{k}.')
        else:
            yield f'{prefix}{k}', v


def _overrides(**changes):
    with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
        p = yaml.safe_load(f)['qr_reader']['ros__parameters']
    with open(os.path.join(SHARE, 'config', 'cameras.yaml')) as f:
        cams = yaml.safe_load(f)['/**']['ros__parameters']
    for name in cams['cameras']['names']:
        cams['cameras'][name].update(image_topic=f'/qrtest/{name}/image',
                                     transport='raw')
    p.update(dict(_flatten(cams)))
    p.update(stats_log_period_s=60.0, **changes)
    return [Parameter(k, value=v) for k, v in p.items()]


def _frame(code_text=None, scale=1.0, module_px=6, size=(720, 1280)):
    img = np.full(size, 150, np.uint8)
    box = None
    if code_text:
        code = raster(qr_modules(code_text), module_px)
        if scale != 1.0:
            code = cv2.resize(code, None, fx=scale, fy=scale,
                              interpolation=cv2.INTER_AREA)
        h, w = code.shape
        y, x = 200, 400
        img[y:y + h, x:x + w] = code
        box = (x + w / 2.0, y + h / 2.0, float(w), float(h))
    return img, box


class Rig:
    """Node, probe and a spinning executor."""

    def __init__(self, **changes):
        self.node = QrReaderNode(parameter_overrides=_overrides(**changes))
        self.probe = rclpy.create_node('qr_probe')
        self.decodes = []
        self.probe.create_subscription(
            QrDecode, '/perception/qr',
            lambda m: self.decodes.append((time.monotonic(), m)), INTERNAL)
        self.img_pubs = {c: self.probe.create_publisher(
            Image, f'/qrtest/{c}/image', qos_profile_sensor_data)
            for c in ('front', 'left', 'right')}
        self.det_pubs = {c: self.probe.create_publisher(
            Detection2DArray, f'/perception/detections/{c}', INTERNAL)
            for c in ('front', 'left', 'right')}
        self.state_pub = self.probe.create_publisher(
            MissionState, '/mission/state', MISSION_STATE)
        self.ex = MultiThreadedExecutor()
        self.ex.add_node(self.node)
        self.ex.add_node(self.probe)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()
        assert wait(lambda: all(p.get_subscription_count()
                                for p in self.img_pubs.values()))

    def image(self, camera, img, stamp):
        msg = Image(height=img.shape[0], width=img.shape[1],
                    encoding='mono8', step=img.shape[1],
                    data=img.tobytes())
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = int(round((stamp % 1) * 1e9))
        msg.header.frame_id = f'{camera}_optical'
        self.img_pubs[camera].publish(msg)

    def detection(self, camera, stamp, box, cls='qr_code'):
        out = Detection2DArray()
        out.header.stamp.sec = int(stamp)
        out.header.stamp.nanosec = int(round((stamp % 1) * 1e9))
        d = Detection2D()
        d.bbox.center.position.x, d.bbox.center.position.y = box[0], box[1]
        d.bbox.size_x, d.bbox.size_y = box[2], box[3]
        h = ObjectHypothesisWithPose()
        h.hypothesis.class_id = cls
        d.results.append(h)
        out.detections.append(d)
        self.det_pubs[camera].publish(out)

    def state(self, value):
        self.state_pub.publish(MissionState(state=value))

    def stream(self, camera, img, seconds, start=100.0):
        """Publish frames in real time; return their stamps."""
        stamps = []
        t0 = time.monotonic()
        for i in range(int(seconds * FPS)):
            stamp = start + i / FPS
            self.image(camera, img, stamp)
            stamps.append(stamp)
            delay = t0 + (i + 1) / FPS - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        return stamps

    def texts(self, camera=None):
        return [m.text for _, m in self.decodes
                if camera is None or m.camera == camera]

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
def rig():
    rclpy.init()
    made = []

    def make(**changes):
        r = Rig(**changes)
        made.append(r)
        return r
    yield make
    for r in made:
        r.close()
    rclpy.shutdown()


def test_scan_rates_per_camera(rig):
    """Scan rate within 10% of scan_rate_hz, by image time."""
    r = rig()
    img, _ = _frame(BIG)
    seconds = 6.0
    threads = [threading.Thread(target=r.stream, args=(c, img, seconds))
               for c in ('front', 'left', 'right')]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    time.sleep(0.5)
    for camera, rate in (('front', 1.0), ('left', 3.0), ('right', 3.0)):
        n = len(r.texts(camera))
        measured = n / seconds
        assert abs(measured - rate) <= 0.1 * rate + 1.0 / seconds, \
            (camera, n, measured)
        assert set(r.texts(camera)) == {BIG}
    bbox = r.decodes[0][1].bbox
    assert 400 < bbox.center.position.x < 600 and bbox.size_x > 100


def test_front_scan_rate_rises_while_left_is_silent(rig):
    """Fallback (6.3): front 1 Hz, 4 Hz with left lost, 1 Hz again."""
    r = rig(fallback_watch_cameras=['left'], fallback_scan_rate_hz=[4.0],
            detector_fallback_rate_hz=[20.0], camera_lost_s=1.0,
            camera_startup_s=1000.0)
    img, _ = _frame(BIG)
    plain, _ = _frame()
    seconds = 4.0
    counts, rates = [], []
    start = 100.0
    for left_sending in (True, False, True):
        if left_sending:
            r.stream('left', plain, 1.0, start)    # left seen again
            start += 1.0
        else:
            time.sleep(2.0)                        # > camera_lost_s
        rates.append(r.node.fallback_state()[1])
        before = len(r.texts('front'))
        threads = [threading.Thread(target=r.stream,
                                    args=('front', img, seconds, start))]
        if left_sending:
            threads.append(threading.Thread(
                target=r.stream, args=('left', plain, seconds, start)))
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        start += seconds
        time.sleep(0.5)
        counts.append(len(r.texts('front')) - before)
    assert rates == [1.0, 4.0, 1.0], rates
    normal1, boosted, normal2 = counts
    assert 3 <= normal1 <= 5, counts
    assert 14 <= boosted <= 18, counts
    assert 3 <= normal2 <= 5, counts


def test_paused_scan_but_crops_continue(rig):
    """No scans during ON_STAIRS or ON_TERRAIN; crops still decode."""
    r = rig()
    big, _ = _frame(BIG)
    small, box = _frame(SMALL, module_px=8, scale=0.16)
    for state in (MissionState.STATE_ON_STAIRS,
                  MissionState.STATE_ON_TERRAIN):
        r.decodes.clear()
        r.state(state)
        time.sleep(0.3)
        r.stream('left', big, 1.0, start=200.0 + 10 * state)
        stamps = r.stream('left', small, 1.0, start=201.0 + 10 * state)
        r.detection('left', stamps[0], box)
        assert wait(lambda: SMALL in r.texts('left'))
        assert BIG not in r.texts()
    r.state(MissionState.STATE_EXPLORING)
    time.sleep(0.3)
    r.decodes.clear()
    r.stream('left', big, 1.0, start=300.0)
    assert wait(lambda: BIG in r.texts('left'))


def test_small_code_only_through_upscaled_crop(rig):
    r = rig()
    small, box = _frame(SMALL, module_px=8, scale=0.16)
    stamps = r.stream('right', small, 1.0)
    time.sleep(0.3)
    assert r.texts() == []                       # too small for the scan
    r.detection('right', stamps[0], box)
    assert wait(lambda: r.texts('right') == [SMALL])
    s = r.node.stats()['right']
    assert s['crops'] == 1 and s['crop_upscaled'] == 1


def test_delayed_detection_matched_by_stamp(rig):
    """A detection 0.5 s late still finds its frame, not the newest one."""
    r = rig()
    small, box = _frame(SMALL, module_px=8, scale=0.16)
    blank, _ = _frame(None)
    stamps = r.stream('left', small, 0.1)
    later = r.stream('left', blank, 0.5, start=stamps[-1] + 1 / FPS)
    assert later
    r.detection('left', stamps[0], box)          # 0.5 s after its frame
    assert wait(lambda: r.texts('left') == [SMALL])


def test_detection_older_than_buffer_dropped_and_counted(rig):
    r = rig(image_buffer_s=0.5)
    small, box = _frame(SMALL, module_px=8, scale=0.16)
    blank, _ = _frame(None)
    stamps = r.stream('left', small, 0.1)
    r.stream('left', blank, 1.0, start=stamps[-1] + 1 / FPS)
    r.detection('left', stamps[0], box)
    assert wait(lambda: r.node.stats()['left']['no_frame'] == 1)
    time.sleep(0.3)
    assert r.texts() == []


def test_other_classes_and_unknown_stamps_ignored(rig):
    r = rig()
    small, box = _frame(SMALL, module_px=8, scale=0.16)
    stamps = r.stream('left', small, 0.2)
    r.detection('left', stamps[0], box, cls='survivor')
    r.detection('left', stamps[0] + 0.01, box)  # not a buffered stamp
    assert wait(lambda: r.node.stats()['left']['no_frame'] == 1)
    time.sleep(0.3)
    assert r.texts() == [] and r.node.stats()['left']['crops'] == 0


def test_decode_published_as_a_qr_detection_to_place(rig):
    """R12: each decode is also a 'qr:<text>' detection, image header kept."""
    r = rig()
    boxes = []
    r.probe.create_subscription(
        Detection2DArray, '/perception/qr_boxes/left', boxes.append,
        INTERNAL)
    img, _ = _frame(BIG)
    stamps = r.stream('left', img, 1.0)
    assert wait(lambda: boxes and r.texts('left'))
    out = boxes[0]
    assert out.header.frame_id == 'left_optical'
    stamp = out.header.stamp.sec + out.header.stamp.nanosec * 1e-9
    assert min(abs(stamp - s) for s in stamps) < 1e-6
    (d,) = out.detections
    assert d.results[0].hypothesis.class_id == 'qr:' + BIG
    assert 400 < d.bbox.center.position.x < 600 and d.bbox.size_x > 100
