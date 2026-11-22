"""
Gazebo sensor rendering against the fake robot's own height world.

Gazebo (gz_world.py) renders the lidar and ToF from the real lab map with
the lab terrain and stairs; the fake robot (FAKE_ROBOT_GZ) moves the model
and relays the data. The robot starts in front of the stairs in (0, 2),
facing them (-x). Checks:
- the relayed /livox/points lie on the height world's surfaces;
- the relayed ToF image matches the fake robot's Python ray cast of the
  same world (the non-Gazebo path);
- after a commanded turn the cloud still lies on the surfaces at the new
  true pose (the KinematicPose plugin moves the model);
- the front camera publishes colour, camera_info and 16UC1 depth whose
  centre pixel matches a ray cast along the camera axis.
Needs a GPU-capable OpenGL (or software rendering) for the gpu_lidar.
"""

import math
import os
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Pose2D, Twist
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
from sim_helpers import HERE
from lite3_locomotion.core.tof_geometry import ToFMount, zone_rays

X0, Y0, YAW0 = 0.95, 2.04, math.pi
ENV = {'FAKE_ROBOT_3D': 'lab',
       'FAKE_ROBOT_MAP': os.path.join(HERE, 'maps', 'arena_lab_real.yaml')}
HALF_L, HALF_W = 0.285, 0.195
ON_SURFACE_M = 0.04
MIN_ON_SURFACE = 0.95
TOF_TOL_M = 0.03


@pytest.mark.rostest
def generate_test_description():
    """Launch Gazebo, the bridge and the fake robot in Gazebo mode."""
    out = tempfile.mkdtemp(prefix='gz_sensors_')
    sdf = gz_world.write_world(out, gz_world.world_from_env('arena_lab', ENV),
                               X0, Y0, camera=True)
    env = gz_world.gz_env(
        os.path.join(get_package_prefix('lite3_sim'), 'lib', 'lite3_sim'),
        f'lite3_gz_sensors_{os.getpid()}')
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


def _rot(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


class TestGzSensors(unittest.TestCase):
    """Compare Gazebo-rendered data with the height world."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('gz_sensors_probe')
        cls.world = gz_world.world_from_env('arena_lab', ENV)
        cls.cloud = None
        cls.tof = None
        cls.pose = None
        n = cls.node
        n.create_subscription(PointCloud2, '/livox/points',
                              lambda m: setattr(cls, 'cloud', m), 10)
        n.create_subscription(Image, '/mission_nav/tof',
                              lambda m: setattr(cls, 'tof', m), 10)
        n.create_subscription(Pose2D, '/sim/pose',
                              lambda m: setattr(cls, 'pose', m), 10)
        cls.cmd = n.create_publisher(Twist, '/sim/cmd_vel', 10)
        cls.color = cls.info = cls.depth = None
        n.create_subscription(Image, '/camera/color/image_raw',
                              lambda m: setattr(cls, 'color', m), 10)
        n.create_subscription(CameraInfo, '/camera/color/camera_info',
                              lambda m: setattr(cls, 'info', m), 10)
        n.create_subscription(Image, '/camera/depth/image_raw',
                              lambda m: setattr(cls, 'depth', m), 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _wait_data(self, limit_s=60.0):
        type(self).cloud = type(self).tof = None
        end = time.monotonic() + limit_s
        while time.monotonic() < end and (self.cloud is None or
                                          self.tof is None):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertIsNotNone(self.cloud, 'no /livox/points from Gazebo')
        self.assertIsNotNone(self.tof, 'no /mission_nav/tof from Gazebo')

    def _body(self, x, y, yaw):
        gz, roll, pitch = self.world.ground_pose(x, y, yaw, HALF_L, HALF_W)
        return np.array([x, y, gz + gz_world.BODY_HEIGHT_M]), \
            _rot(roll, pitch, yaw)

    def _on_surface_fraction(self, x, y, yaw):
        pts = xyz_from_cloud(self.cloud)
        base, body = self._body(x, y, yaw)
        lidar = body @ _rot(0.0, gz_world.LIDAR_PITCH_RAD, 0.0)
        origin = base + body @ np.array(gz_world.LIDAR_XYZ)
        w = pts @ lidar.T + origin
        lo = np.full(len(w), np.inf)
        hi = np.full(len(w), -np.inf)
        r = ON_SURFACE_M
        for dx in (-r, 0.0, r):
            for dy in (-r, 0.0, r):
                h = self.world.height(w[:, 0] + dx, w[:, 1] + dy)
                lo, hi = np.minimum(lo, h), np.maximum(hi, h)
        ok = (w[:, 2] >= lo - r) & (w[:, 2] <= hi + r)
        return len(w), float(ok.mean())

    def test_1_cloud_on_surfaces(self):
        """The rendered cloud lies on the world's surfaces."""
        self._spin(3.0)
        self._wait_data()
        n, frac = self._on_surface_fraction(X0, Y0, YAW0)
        print(f'cloud {n} points, {frac:.3f} on surfaces')
        self.assertGreater(n, 5000)
        self.assertGreaterEqual(frac, MIN_ON_SURFACE)

    def test_2_tof_matches_python_cast(self):
        """The rendered ToF matches the Python ray cast of the same world."""
        self._wait_data()
        got = np.frombuffer(bytes(self.tof.data), dtype='<f4')
        mount = ToFMount(xyz=gz_world.TOF_XYZ, pitch=gz_world.TOF_PITCH_RAD,
                         fov=gz_world.TOF_FOV_RAD)
        base, body = self._body(X0, Y0, YAW0)
        origin = base + body @ np.array(mount.xyz)
        sensor = body @ _rot(0.0, mount.pitch, 0.0)
        want = self.world.cast(origin, zone_rays(mount) @ sensor.T,
                               gz_world.TOF_RANGE_M, 0.005)
        both = np.isfinite(got) & np.isfinite(want)
        err = np.abs(got[both] - want[both])
        print(f'tof: {both.sum()} zones compared, median error '
              f'{np.median(err):.4f} m, max {err.max():.4f} m')
        print('gazebo\n', got.reshape(8, 8).round(2))
        print('python\n', want.reshape(8, 8).round(2))
        self.assertGreaterEqual(both.sum(), 48)
        self.assertLess(float(np.median(err)), TOF_TOL_M)

    def test_3_cloud_follows_turn(self):
        """After a turn the cloud matches the new true pose."""
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            t = Twist()
            t.angular.z = 0.8
            self.cmd.publish(t)
            self._spin(0.05)
        self._spin(1.5)
        self._wait_data()
        self._spin(0.3)
        p = self.pose
        self.assertIsNotNone(p)
        self.assertGreater(abs(math.remainder(p.theta - YAW0, 2 * math.pi)),
                           0.8)
        n, frac = self._on_surface_fraction(p.x, p.y, p.theta)
        _, stale = self._on_surface_fraction(X0, Y0, YAW0)
        print(f'after turn to {p.theta:.2f}: {frac:.3f} on surfaces '
              f'(at the start pose: {stale:.3f})')
        self.assertGreaterEqual(frac, MIN_ON_SURFACE)
        self.assertLess(stale, frac)

    def test_4_front_camera(self):
        """Colour, camera_info and depth arrive; centre depth is right."""
        end = time.monotonic() + 30.0
        while time.monotonic() < end and None in (self.color, self.info,
                                                  self.depth):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertIsNotNone(self.color, 'no colour image')
        self.assertIsNotNone(self.info, 'no camera_info')
        self.assertIsNotNone(self.depth, 'no depth image')
        c, i, d = self.color, self.info, self.depth
        self.assertEqual((c.width, c.height, c.encoding),
                         (gz_world.CAMERA_W, gz_world.CAMERA_H, 'rgb8'))
        self.assertEqual(c.header.frame_id, 'camera_color_optical_frame')
        self.assertEqual(i.header.frame_id, 'camera_color_optical_frame')
        hfov = 2 * math.atan(i.width / 2 / i.k[0])
        self.assertAlmostEqual(hfov, gz_world.CAMERA_HFOV_RAD, places=2)
        self.assertEqual((d.encoding, d.header.frame_id),
                         ('16UC1', 'camera_depth_optical_frame'))
        img = np.frombuffer(bytes(d.data), dtype='<u2')
        img = img.reshape(d.height, d.width)
        got = float(img[d.height // 2 - 2:d.height // 2 + 2,
                        d.width // 2 - 2:d.width // 2 + 2].mean()) / 1000.0
        p = self.pose
        base, body = self._body(p.x, p.y, p.theta)
        origin = base + body @ np.array(gz_world.CAMERA_XYZ)
        axis = body @ _rot(0.0, gz_world.CAMERA_PITCH_RAD, 0.0) @ \
            np.array([1.0, 0.0, 0.0])
        want = float(self.world.cast(origin, axis[None, :], 10.0, 0.005)[0])
        print(f'front depth centre {got:.3f} m, ray cast {want:.3f} m')
        self.assertLess(abs(got - want), 0.03)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
