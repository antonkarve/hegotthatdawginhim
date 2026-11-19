"""
P2 G5: lidar_fusion node with synthetic TF, camera_info, cloud and detections.

The scene is the one in test_fusion.py: a level front camera 0.4 m above the
floor facing +x, a 0.45 m wall at x = 2 m, and a person 2 m behind it.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_perception.core.projection import matrix_quaternion
from lite3_perception_interfaces.msg import LocatedDetectionArray
import numpy as np
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
import yaml

from test_fusion import (  # noqa: I100 (test helper, same folder)
    box_around, camera_to_arena, K, scene, WALL_X)

SHARE = get_package_share_directory('lite3_perception')
CONFIG = os.path.join(SHARE, 'config')
FRONT_FRAME = 'camera_color_optical_frame'
LEFT_FRAME = 'cam_left_optical_frame'
TIMEOUT_S = 10.0
TF_WAIT_S = 0.3


@pytest.mark.rostest
def generate_test_description():
    """Launch lidar_fusion with perception.yaml and test frames."""
    with open(os.path.join(CONFIG, 'perception.yaml'), 'r') as f:
        params = dict(yaml.safe_load(f)['lidar_fusion']['ros__parameters'])
    params.update({'fixed_frame': 'odom', 'tf_wait_s': TF_WAIT_S})
    return LaunchDescription([
        Node(package='lite3_perception', executable='lidar_fusion_node',
             name='lidar_fusion', output='screen',
             parameters=[os.path.join(CONFIG, 'cameras.yaml'), params]),
        launch_testing.actions.ReadyToTest(),
    ])


def _tf(parent, child, matrix):
    t = TransformStamped()
    t.header.frame_id = parent
    t.child_frame_id = child
    (t.transform.translation.x, t.transform.translation.y,
     t.transform.translation.z) = (float(v) for v in matrix[:3, 3])
    (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
     t.transform.rotation.w) = matrix_quaternion(matrix[:3, :3])
    return t


def _detection(frame, stamp, cls, box):
    msg = Detection2DArray()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    d = Detection2D()
    d.bbox.center.position.x, d.bbox.center.position.y = box.cx, box.cy
    d.bbox.size_x, d.bbox.size_y = box.w, box.h
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id = cls
    hyp.hypothesis.score = 0.8
    d.results.append(hyp)
    msg.detections.append(d)
    return msg


class TestLidarFusionNode(unittest.TestCase):
    """Detections in, located detections out."""

    @classmethod
    def setUpClass(cls):
        """Publish frames, camera_info and the cloud from a probe node."""
        rclpy.init()
        cls.probe = rclpy.create_node('p2_fusion_probe')
        cls.static = StaticTransformBroadcaster(cls.probe)
        t_cam = camera_to_arena()
        cls.static.sendTransform([
            _tf('arena', 'odom', np.eye(4)),
            _tf('odom', 'livox_frame', np.eye(4)),
            _tf('odom', FRONT_FRAME, t_cam),
        ])
        cls.t_cam = t_cam
        cls.cloud_pub = cls.probe.create_publisher(
            point_cloud2.PointCloud2, '/livox/points', qos_profile_sensor_data)
        cls.info_pub = cls.probe.create_publisher(
            CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
        cls.front_pub = cls.probe.create_publisher(
            Detection2DArray, '/perception/detections/front', 10)
        cls.left_pub = cls.probe.create_publisher(
            Detection2DArray, '/perception/detections/left', 10)
        cls.located = []
        cls.rejected = []
        cls.probe.create_subscription(
            LocatedDetectionArray, '/perception/located',
            cls.located.append, 10)
        cls.probe.create_subscription(
            LocatedDetectionArray, '/perception/debug/rejected',
            cls.rejected.append, 10)
        cls.points = scene().astype(np.float32)
        cls.probe.create_timer(0.1, cls._publish_inputs)

    @classmethod
    def tearDownClass(cls):
        """Shut the probe node down."""
        cls.probe.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _publish_inputs(cls):
        now = cls.probe.get_clock().now().to_msg()
        cls.cloud_pub.publish(point_cloud2.create_cloud_xyz32(
            Header(stamp=now, frame_id='livox_frame'), cls.points))
        info = CameraInfo()
        info.header = Header(stamp=now, frame_id=FRONT_FRAME)
        info.width, info.height = 640, 480
        info.k = K
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        cls.info_pub.publish(info)

    def _spin_until(self, predicate, timeout=TIMEOUT_S):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.probe, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def _wait_ready(self):
        # A few scans and camera_info messages before the first detection.
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(self.probe, timeout_sec=0.05)

    def _send(self, pub, frame, cls_name, box):
        stamp = self.probe.get_clock().now().to_msg()
        sec = stamp.sec + stamp.nanosec * 1e-9
        pub.publish(_detection(frame, stamp, cls_name, box))
        return sec

    def _result(self, sec):
        def match():
            for m in self.located:
                if abs(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                       - sec) < 1e-6:
                    return m
            return None
        self.assertTrue(self._spin_until(lambda: match() is not None),
                        'no located detections for the frame')
        return match()

    def test_print_located_and_person_rejected(self):
        """A print on the wall gets the wall's position; a person is rejected."""
        self._wait_ready()
        box = box_around(np.array([[WALL_X, -0.1, 0.05], [WALL_X, 0.1, 0.35]]),
                         self.t_cam)
        msg = self._result(self._send(self.front_pub, FRONT_FRAME, 'survivor',
                                      box))
        self.assertEqual(msg.header.frame_id, 'arena')
        (ld,) = msg.detections
        self.assertEqual(ld.camera, 'front')
        self.assertTrue(ld.has_position and ld.valid)
        self.assertAlmostEqual(ld.position.x, WALL_X, delta=0.02)
        self.assertAlmostEqual(ld.position.y, 0.0, delta=0.02)
        self.assertAlmostEqual(ld.range_m, WALL_X, delta=0.02)
        self.assertAlmostEqual(ld.camera_position.z, 0.4, delta=1e-6)

        box = box_around(np.array([[WALL_X + 2, -0.2, 0.0],
                                   [WALL_X + 2, 0.2, 1.7]]), self.t_cam)
        sec = self._send(self.front_pub, FRONT_FRAME, 'survivor', box)
        (ld,) = self._result(sec).detections
        self.assertFalse(ld.valid)
        self.assertGreater(ld.top_height_m, 0.6)
        self.assertTrue(self._spin_until(lambda: any(
            abs(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - sec)
            < 1e-6 for m in self.rejected)), 'no rejected message')

    def test_missing_tf_gives_no_position_after_wait(self):
        """A camera without TF is published after tf_wait_s, unlocated."""
        self._wait_ready()
        sent = time.monotonic()
        sec = self._send(self.left_pub, LEFT_FRAME, 'survivor',
                         box_around(np.array([[WALL_X, -0.1, 0.05],
                                              [WALL_X, 0.1, 0.35]]),
                                    self.t_cam))
        (ld,) = self._result(sec).detections
        self.assertGreaterEqual(time.monotonic() - sent, TF_WAIT_S * 0.9)
        self.assertEqual(ld.camera, 'left')
        self.assertFalse(ld.has_position)
        self.assertTrue(ld.valid)

    def test_empty_frame_is_published(self):
        """Empty detection arrays still give one located message."""
        self._wait_ready()
        stamp = self.probe.get_clock().now().to_msg()
        msg = Detection2DArray()
        msg.header.frame_id = FRONT_FRAME
        msg.header.stamp = stamp
        self.front_pub.publish(msg)
        out = self._result(stamp.sec + stamp.nanosec * 1e-9)
        self.assertEqual(len(out.detections), 0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The node exits cleanly."""

    def test_exit_code(self, proc_info):
        """Exit code 0 (or SIGINT) after shutdown."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
