"""
P1 G8: detector node behaviour with synthetic camera input.

Needs the exported model installed with the package (see
test_model_fixture.py); without it the detector exits and these tests fail.

Three detector instances run: 'detector' with the debug image on,
'detector_nodebug' with it off and its own topic prefixes, and
'fallback/detector', which raises the front rate while the left camera is
silent (spec 6.1). The first two have the fallback off, so their rates are
the configured ones even though no right-camera frames are sent.
"""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import cv2
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
from lite3_perception.contract_qos import MISSION_STATE
from lite3_perception.internal_qos import INTERNAL
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from vision_msgs.msg import Detection2DArray
import yaml

SHARE = get_package_share_directory('lite3_perception')
CONFIG = os.path.join(SHARE, 'config')
FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       'fixtures', 'front_snap_0016.jpg')
SOURCE_HZ = 30.0
TAPE_A, TAPE_B = (60, 400), (580, 430)      # red line drawn for the tape test
TIMEOUT_S = 20.0


def _detector(name, namespace, extra):
    """Build a detector from perception.yaml's 'detector' block plus extra."""
    with open(os.path.join(CONFIG, 'perception.yaml'), 'r') as f:
        params = dict(yaml.safe_load(f)['detector']['ros__parameters'])
    params.update(extra)
    params['classes_path'] = os.path.join(CONFIG, 'classes.yaml')
    return Node(
        package='lite3_perception', executable='detector_node', name=name,
        namespace=namespace, output='screen',
        parameters=[os.path.join(CONFIG, 'cameras.yaml'), params])


@pytest.mark.rostest
def generate_test_description():
    """Launch three detectors: debug image on and off, fallback on."""
    return LaunchDescription([
        _detector('detector', '', {'publish_debug_image': True,
                                   'fallback_camera': ''}),
        _detector('detector', 'nodebug', {
            'publish_debug_image': False,
            'fallback_camera': '',
            'detections_topic_prefix': '/nodebug/detections',
            'debug_image_topic_prefix': '/nodebug/debug'}),
        _detector('detector', 'fallback', {
            'publish_debug_image': False,
            'fallback_camera': 'front',
            'fallback_watch_cameras': ['left'],
            'fallback_rate_hz': [20.0],
            'camera_lost_s': 1.0,
            'camera_startup_s': 1000.0,
            'detections_topic_prefix': '/fallback/detections',
            'debug_image_topic_prefix': '/fallback/debug'}),
        launch_testing.actions.ReadyToTest(),
    ])


class TestDetectorNode(unittest.TestCase):
    """Synthetic frames in, detections out."""

    @classmethod
    def setUpClass(cls):
        """Start a probe node and prepare the fixture frames."""
        rclpy.init()
        cls.probe = rclpy.create_node('p1_detector_probe')
        img = cv2.imread(FIXTURE)
        ok, jpeg = cv2.imencode('.jpg', img)
        assert ok
        cls.jpeg = jpeg.tobytes()
        taped = img.copy()
        cv2.line(taped, TAPE_A, TAPE_B, (40, 35, 200), 6)
        ok, jpeg = cv2.imencode('.jpg', taped)
        assert ok
        cls.jpeg_tape = jpeg.tobytes()
        cls.rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        cls.next_stamp = 1000.0
        cls.front_pub = cls.probe.create_publisher(
            CompressedImage, '/camera/color/image_raw/compressed',
            qos_profile_sensor_data)
        cls.left_pub = cls.probe.create_publisher(
            Image, '/cam_left/image_raw', qos_profile_sensor_data)
        cls.state_pub = cls.probe.create_publisher(
            MissionState, '/mission/state', MISSION_STATE)

    @classmethod
    def tearDownClass(cls):
        """Shut the probe node down."""
        cls.probe.destroy_node()
        rclpy.shutdown()

    def _spin_until(self, condition, timeout_s=TIMEOUT_S):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not condition():
            rclpy.spin_once(self.probe, timeout_sec=0.05)
        return condition()

    def _spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.probe, timeout_sec=0.02)

    def _wait_subscribed(self, pub, count=3):
        self.assertTrue(self._spin_until(
            lambda: pub.get_subscription_count() >= count),
            f'detectors not subscribed to {pub.topic_name}')

    def _publish(self, camera, n, also_left=False, settle=1.0, jpeg=None):
        """
        Publish n frames at SOURCE_HZ in stamp time; return the stamps.

        With also_left, a left frame with the same stamp goes out with
        every frame. Then spin for settle seconds to collect the outputs.
        """
        stamps = []
        for _ in range(n):
            t = type(self).next_stamp
            type(self).next_stamp += 1.0 / SOURCE_HZ
            stamps.append(self._send(camera, t, jpeg))
            if also_left:
                self._send('left', t)
            self._spin_for(1.0 / SOURCE_HZ)
        self._spin_for(settle)
        return stamps

    def _send(self, camera, t, jpeg=None):
        sec = int(t)
        nanosec = int(round((t - sec) * 1e9))
        if camera == 'front':
            msg = CompressedImage(format='jpeg', data=jpeg or self.jpeg)
            msg.header.frame_id = 'camera_color_optical_frame'
            pub = self.front_pub
        else:
            h, w = self.rgb.shape[:2]
            msg = Image(height=h, width=w, encoding='rgb8', step=w * 3,
                        data=self.rgb.tobytes())
            msg.header.frame_id = 'cam_left_optical_frame'
            pub = self.left_pub
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nanosec
        pub.publish(msg)
        return sec, nanosec

    def test_front_detections_copy_header(self):
        """Front frames give detections with the image header, at 10 Hz."""
        out = []
        self.probe.create_subscription(
            Detection2DArray, '/perception/detections/front', out.append,
            INTERNAL)
        self._wait_subscribed(self.front_pub)
        stamps = self._publish('front', 60)          # 2 s of stamp time
        self.assertTrue(9 <= len(out) <= 21, f'{len(out)} outputs')
        for msg in out:
            self.assertEqual(msg.header.frame_id,
                             'camera_color_optical_frame')
            self.assertIn((msg.header.stamp.sec, msg.header.stamp.nanosec),
                          stamps)
        with_survivor = [m for m in out if any(
            r.hypothesis.class_id == 'survivor'
            for d in m.detections for r in d.results)]
        self.assertTrue(with_survivor, 'no survivor detected in fixture')
        d = with_survivor[0].detections[0]
        self.assertAlmostEqual(d.bbox.center.position.x, 310, delta=30)
        self.assertAlmostEqual(d.bbox.center.position.y, 315, delta=30)
        self.assertEqual(d.header.stamp, with_survivor[0].header.stamp)
        self.assertFalse([r for m in out for d in m.detections
                          for r in d.results
                          if r.hypothesis.class_id == 'final_tape'],
                         'tape found in a frame without one')

    def test_front_tape_is_a_rotated_box(self):
        """A red floor line gives one final_tape rotated box (spec 8.6)."""
        out = []
        self.probe.create_subscription(
            Detection2DArray, '/perception/detections/front', out.append,
            INTERNAL)
        self._wait_subscribed(self.front_pub)
        self._publish('front', 30, jpeg=self.jpeg_tape)
        tapes = [d for m in out for d in m.detections
                 if d.results and d.results[0].hypothesis.class_id ==
                 'final_tape']
        self.assertTrue(len(tapes) >= 5, f'{len(tapes)} tape boxes')
        d = tapes[-1]
        (ax, ay), (bx, by) = TAPE_A, TAPE_B
        self.assertAlmostEqual(d.bbox.center.position.x, (ax + bx) / 2,
                               delta=8)
        self.assertAlmostEqual(d.bbox.center.position.y, (ay + by) / 2,
                               delta=8)
        self.assertAlmostEqual(d.bbox.center.theta,
                               math.atan2(by - ay, bx - ax), delta=0.03)
        self.assertAlmostEqual(d.bbox.size_x, math.hypot(bx - ax, by - ay),
                               delta=15)
        self.assertLess(d.bbox.size_y, 15)
        self.assertGreater(d.results[0].hypothesis.score, 0.8)

    def test_on_stairs_lowers_side_rate(self):
        """Left camera: 3 Hz, then 1 Hz on ON_STAIRS, then 3 Hz again."""
        out = []
        self.probe.create_subscription(
            Detection2DArray, '/perception/detections/left', out.append,
            INTERNAL)
        self._wait_subscribed(self.left_pub)
        self._wait_subscribed(self.state_pub)
        counts = []
        for state in (MissionState.STATE_EXPLORING,
                      MissionState.STATE_ON_STAIRS,
                      MissionState.STATE_EXPLORING):
            self.state_pub.publish(MissionState(state=state))
            self._spin_for(0.5)
            before = len(out)
            self._publish('left', 90)                # 3 s of stamp time
            counts.append(len(out) - before)
        normal1, reduced, normal2 = counts
        self.assertTrue(8 <= normal1 <= 10, counts)
        self.assertTrue(2 <= reduced <= 4, counts)
        self.assertTrue(8 <= normal2 <= 10, counts)
        self.assertEqual(out[0].header.frame_id, 'cam_left_optical_frame')

    def test_front_rate_rises_while_left_is_silent(self):
        """Fallback: front 10 Hz, 20 Hz with left lost, 10 Hz again."""
        out = []
        self.probe.create_subscription(
            Detection2DArray, '/fallback/detections/front', out.append,
            INTERNAL)
        self._wait_subscribed(self.front_pub)
        self._wait_subscribed(self.left_pub)
        counts = []
        for left_sending in (True, False, True):
            # Before each phase, long enough for the detector to see the
            # change (camera_lost_s 1 s, health check every 0.5 s).
            if left_sending:
                self._publish('front', 30, also_left=True, settle=0.0)
            else:
                self._spin_for(2.0)
            before = len(out)
            self._publish('front', 30, also_left=left_sending)
            counts.append(len(out) - before)
        normal1, boosted, normal2 = counts
        self.assertTrue(8 <= normal1 <= 12, counts)
        self.assertTrue(17 <= boosted <= 22, counts)
        self.assertTrue(8 <= normal2 <= 12, counts)

    def test_debug_image_only_when_enabled(self):
        """The debug-enabled detector publishes images; the other does not."""
        raw, jpeg, other = [], [], []
        self.probe.create_subscription(
            Image, '/perception/debug/front/image', raw.append, 1)
        self.probe.create_subscription(
            CompressedImage, '/perception/debug/front/image/compressed',
            jpeg.append, 1)
        self.probe.create_subscription(
            Detection2DArray, '/nodebug/detections/front', other.append,
            INTERNAL)
        self._wait_subscribed(self.front_pub)
        self._publish('front', 30)
        self.assertTrue(raw and jpeg, f'raw {len(raw)} jpeg {len(jpeg)}')
        self.assertEqual(raw[-1].encoding, 'bgr8')
        self.assertLessEqual(raw[-1].width, 640)
        self.assertEqual(jpeg[-1].format, 'jpeg')
        # debug_image_rate_hz (1 Hz) over 30 frames, 1 s of stamps: at most 2.
        self.assertLessEqual(len(jpeg), 2, f'jpeg {len(jpeg)}')
        self.assertTrue(other, 'second detector produced nothing')
        for topic in ('/nodebug/debug/front/image',
                      '/nodebug/debug/front/image/compressed'):
            self.assertEqual(self.probe.count_publishers(topic), 0, topic)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Both detectors exit cleanly."""

    def test_exit_codes(self, proc_info):
        """Exit code 0 (or SIGINT) for both processes."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2])
