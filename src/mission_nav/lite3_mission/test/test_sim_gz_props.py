"""
Gazebo props: a QR code on the wall is visible in the simulated camera.

The real lab map with the lab props (test/props/arena_lab.yaml) and the
front camera. The robot stands in (1, 2) facing the +x wall, where qr_b
hangs. Checks: OpenCV finds a QR code in the colour image, where the sheet
projects through camera_info; the lidar cloud still lies on the world's
surfaces with the props (floor boxes) in it.
"""

import math
import os
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
import cv2
import launch
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from fake_robot import xyz_from_cloud
import gz_world
import sim_props
from sim_helpers import HERE

X0, Y0, YAW0 = 0.85, 2.04, 0.0
ENV = {'FAKE_ROBOT_3D': 'lab',
       'FAKE_ROBOT_MAP': os.path.join(HERE, 'maps', 'arena_lab_real.yaml'),
       'FAKE_ROBOT_PROPS': os.path.join(HERE, 'props', 'arena_lab.yaml')}
QR_POS_TOL_PX = 40
ON_SURFACE_M = 0.04
MIN_ON_SURFACE = 0.95


@pytest.mark.rostest
def generate_test_description():
    """Launch Gazebo with props and camera, the bridge, the fake robot."""
    out = tempfile.mkdtemp(prefix='gz_props_')
    sdf = gz_world.write_world(
        out, gz_world.world_from_env('arena_lab', ENV), X0, Y0, camera=True,
        props=gz_world.props_from_env(ENV))
    env = gz_world.gz_env(
        os.path.join(get_package_prefix('lite3_sim'), 'lib', 'lite3_sim'),
        f'lite3_gz_props_{os.getpid()}')
    robot_env = dict(ENV, FAKE_ROBOT_GZ='1', FAKE_ROBOT_GZ_CAMERA='1')
    return launch.LaunchDescription([
        ExecuteProcess(cmd=['ign', 'gazebo', '-s', '-r', '-v', '2', sdf],
                       output='screen', additional_env=env,
                       sigterm_timeout='5'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=gz_world.bridge_args(True), output='screen',
             additional_env=env),
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'fake_robot.py'),
                            'arena_lab', str(X0), str(Y0), str(YAW0)],
                       output='screen', additional_env=robot_env),
        launch_testing.actions.ReadyToTest(),
    ])


class TestGzProps(unittest.TestCase):
    """Props in the rendered data."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('gz_props_probe')
        cls.world = gz_world.world_from_env('arena_lab', ENV)
        cls.msgs = {}
        for topic, typ in (('/camera/color/image_raw', Image),
                           ('/camera/color/camera_info', CameraInfo),
                           ('/livox/points', PointCloud2)):
            cls.node.create_subscription(
                typ, topic, lambda m, t=topic: cls.msgs.__setitem__(t, m), 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait(self, topics, limit_s=60.0):
        for t in topics:
            self.msgs.pop(t, None)
        end = time.monotonic() + limit_s
        while time.monotonic() < end and any(t not in self.msgs
                                             for t in topics):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for t in topics:
            self.assertIn(t, self.msgs, f'nothing on {t}')

    def test_qr_visible_where_expected(self):
        """Find the QR code with OpenCV where the sheet projects."""
        time.sleep(3.0)
        self._wait(['/camera/color/image_raw', '/camera/color/camera_info'])
        img_msg = self.msgs['/camera/color/image_raw']
        info = self.msgs['/camera/color/camera_info']
        img = np.frombuffer(bytes(img_msg.data), np.uint8).reshape(
            img_msg.height, img_msg.width, 3)
        found, pts = cv2.QRCodeDetector().detect(
            cv2.cvtColor(img, cv2.COLOR_RGB2GRAY))
        self.assertTrue(found, 'no QR code in the simulated camera image')
        centre = pts.reshape(-1, 2).mean(axis=0)
        # Project the sheet centre: robot level here (flat floor).
        qr = next(pp for pp in sim_props.place_prints(
            self.world, gz_world.props_from_env(ENV).prints)
            if pp.spec.name == 'qr_b')
        cam = np.array([X0 + gz_world.CAMERA_XYZ[0],
                        Y0 + gz_world.CAMERA_XYZ[1],
                        gz_world.BODY_HEIGHT_M + gz_world.CAMERA_XYZ[2]])
        d = np.array([qr.x, qr.y, qr.z]) - cam
        p = gz_world.CAMERA_PITCH_RAD
        fwd = d[0] * math.cos(p) - d[2] * math.sin(p)
        up = d[0] * math.sin(p) + d[2] * math.cos(p)
        u = info.k[2] - info.k[0] * d[1] / fwd
        v = info.k[5] - info.k[4] * up / fwd
        print(f'QR found at ({centre[0]:.0f}, {centre[1]:.0f}) px, '
              f'expected ({u:.0f}, {v:.0f})')
        self.assertLess(math.hypot(centre[0] - u, centre[1] - v),
                        QR_POS_TOL_PX)

    def test_cloud_on_surfaces_with_props(self):
        """The rendered cloud fits the height world including the boxes."""
        self._wait(['/livox/points'])
        pts = xyz_from_cloud(self.msgs['/livox/points'])
        p = gz_world.LIDAR_PITCH_RAD
        rot = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0],
                        [-math.sin(p), 0, math.cos(p)]])
        origin = np.array([X0, Y0, gz_world.BODY_HEIGHT_M]) + \
            np.array(gz_world.LIDAR_XYZ)
        w = pts @ rot.T + origin
        lo = np.full(len(w), np.inf)
        hi = np.full(len(w), -np.inf)
        r = ON_SURFACE_M
        for dx in (-r, 0.0, r):
            for dy in (-r, 0.0, r):
                h = self.world.height(w[:, 0] + dx, w[:, 1] + dy)
                lo, hi = np.minimum(lo, h), np.maximum(hi, h)
        frac = float(((w[:, 2] >= lo - r) & (w[:, 2] <= hi + r)).mean())
        print(f'cloud {len(w)} points, {frac:.3f} on surfaces')
        self.assertGreaterEqual(frac, MIN_ON_SURFACE)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
