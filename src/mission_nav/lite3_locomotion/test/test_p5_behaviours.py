"""
P5: curtain_behaviour against stand-ins (plan tasks 3 and 6).

The stand-in robot does what /cmd_vel/behaviour tells it and publishes
its pose as TF map -> base_footprint; set_gait, slam_toolbox's pause
service and parameter, the IMU and the scan are stand-ins too.

1. Terrain cell crossed straight: terrain gait, straight line, normal gait.
2. Terrain cell with a turn at its centre.
3. Curtain: pushed straight through in the terrain gait, which is kept at
   the end (a terrain cell is assumed behind every curtain).
4. A wall taken for a curtain: no progress, back off, fail.
5. Lidar covered: reported, SLAM paused, turned in arcs both ways, clear
   again, SLAM resumed.
6. Lidar stays covered: gives up, SLAM stays paused.
2b (2026-11-26, run9). A wall in the scan before the end of a terrain
   crossing: stopped with "wall ahead" well short of it. The stand-in scan
   now shows open floor (6 m) unless a test sets a wall; before, it showed
   1.5 m all round whatever the robot's position, which the new wall check
   reads as a wall inside a 2.04 m crossing.
"""

import math
import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_mission_nav_interfaces.action import (
    ClearLidar, CrossTerrain, PushCurtain)
from lite3_mission_nav_interfaces.srv import SetGait
import pytest
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy)
from sensor_msgs.msg import Imu, LaserScan
from slam_toolbox.srv import Pause
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster

DT = 0.02
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.mark.rostest
def generate_test_description():
    """Launch curtain_behaviour with its package config."""
    config = os.path.join(get_package_share_directory('lite3_locomotion'),
                          'config', 'locomotion.yaml')
    node = launch_ros.actions.Node(
        package='lite3_locomotion', executable='curtain_behaviour_node',
        parameters=[config, {'shake_timeout_s': 12.0}], output='screen')
    return launch.LaunchDescription([node,
                                     launch_testing.actions.ReadyToTest()])


class Stubs:
    """A robot that obeys the behaviour's velocity, and its services."""

    def __init__(self):
        n = self.node = rclpy.create_node('p5_behaviour_stubs')
        cb = ReentrantCallbackGroup()
        self.x = self.y = self.yaw = 0.0
        self.wall_x = None                  # the robot cannot pass this x
        self.scan_wall_x = None             # a wall across x in the scan
        self.cmd = (0.0, 0.0, 0.0)
        self.cmds = []                      # (vx, vy, wz)
        self.yaws = []
        self.gaits = []
        self.slam_paused = False
        self.slam_toggles = 0
        self.scan_covered = False
        self.uncover_after_turn = None      # total rad; None: stays covered
        self.turned = 0.0
        self.covered_msgs = []
        self.tf = TransformBroadcaster(n)
        self.scan_pub = n.create_publisher(LaserScan, '/mission_nav/scan',
                                           qos_profile_sensor_data)
        self.imu_pub = n.create_publisher(Imu, '/imu/data',
                                          qos_profile_sensor_data)
        n.create_service(SetGait, '/mission_nav/set_gait', self._gait,
                         callback_group=cb)
        n.create_service(Pause, '/slam_toolbox/pause_new_measurements',
                         self._pause, callback_group=cb)
        n.create_service(GetParameters, '/slam_toolbox/get_parameters',
                         self._params, callback_group=cb)
        n.create_subscription(Twist, '/cmd_vel/behaviour', self._on_cmd, 50,
                              callback_group=cb)
        n.create_subscription(Bool, '/mission_nav/lidar_covered',
                              lambda m: self.covered_msgs.append(m.data),
                              LATCHED, callback_group=cb)
        self.terrain = ActionClient(n, CrossTerrain,
                                    '/mission_nav/cross_terrain',
                                    callback_group=cb)
        self.curtain = ActionClient(n, PushCurtain,
                                    '/mission_nav/push_curtain',
                                    callback_group=cb)
        self.lidar = ActionClient(n, ClearLidar, '/mission_nav/clear_lidar',
                                  callback_group=cb)
        n.create_timer(DT, self._step, callback_group=cb)
        n.create_timer(0.1, self._sensors, callback_group=cb)
        self.ex = MultiThreadedExecutor(num_threads=4)
        self.ex.add_node(n)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()

    def close(self):
        """Stop spinning."""
        self.ex.shutdown()
        self.node.destroy_node()

    def reset(self, x=0.0, y=0.0, yaw=0.0):
        """Put the robot at a pose and forget the record."""
        self.x, self.y, self.yaw = x, y, yaw
        self.wall_x = None
        self.scan_wall_x = None
        self.cmds, self.yaws, self.gaits = [], [], []
        self.slam_paused, self.slam_toggles = False, 0
        self.scan_covered, self.turned = False, 0.0
        self.uncover_after_turn = None
        time.sleep(0.3)

    def _on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)
        self.cmds.append(self.cmd)

    def _step(self):
        vx, vy, wz = self.cmd
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        nx = self.x + (c * vx - s * vy) * DT
        if self.wall_x is None or nx <= self.wall_x:
            self.x = nx
            self.y += (s * vx + c * vy) * DT
        self.yaw += wz * DT
        self.turned += abs(wz) * DT
        if self.scan_covered and self.uncover_after_turn is not None and \
                self.turned >= self.uncover_after_turn:
            self.scan_covered = False
        self.yaws.append(self.yaw)
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_footprint'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z = math.sin(self.yaw / 2)
        t.transform.rotation.w = math.cos(self.yaw / 2)
        self.tf.sendTransform(t)

    def _sensors(self):
        scan = LaserScan()
        scan.header.stamp = self.node.get_clock().now().to_msg()
        scan.header.frame_id = 'base_footprint'
        scan.angle_min, scan.angle_increment = -math.pi, math.radians(0.5)
        scan.range_min, scan.range_max = 0.45, 12.0
        scan.angle_max = scan.angle_min + 719 * scan.angle_increment
        scan.ranges = [math.inf if self.scan_covered else 6.0] * 720
        if self.scan_wall_x is not None and not self.scan_covered:
            # Seen straight ahead by a robot facing +x; nearer than the
            # minimum range it gives no return.
            d = self.scan_wall_x - self.x
            for i in range(720):
                a = scan.angle_min + i * scan.angle_increment
                if abs(a) < math.radians(30):
                    r = d / math.cos(a)
                    scan.ranges[i] = r if r >= scan.range_min else math.inf
        self.scan_pub.publish(scan)
        imu = Imu()
        imu.orientation.w = 1.0
        self.imu_pub.publish(imu)

    def _gait(self, req, res):
        self.gaits.append(req.gait)
        res.success = True
        return res

    def _pause(self, req, res):
        self.slam_paused = not self.slam_paused
        self.slam_toggles += 1
        res.status = True
        return res

    def _params(self, req, res):
        res.values = [ParameterValue(type=1, bool_value=self.slam_paused)]
        return res

    def call(self, client, goal, timeout=90.0):
        """Send a goal and return its result (or None on timeout)."""
        if not client.wait_for_server(timeout_sec=10.0):
            return None
        fut = client.send_goal_async(goal)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return None
        rfut = handle.get_result_async()
        while not rfut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return rfut.result().result if rfut.done() else None


def _pose(x, y, yaw=0.0):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z = math.sin(yaw / 2)
    p.pose.orientation.w = math.cos(yaw / 2)
    return p


class TestBehaviours(unittest.TestCase):
    """Terrain, curtain and covered lidar against stand-ins."""

    @classmethod
    def setUpClass(cls):
        """Start the stubs."""
        rclpy.init()
        cls.s = Stubs()

    @classmethod
    def tearDownClass(cls):
        """Stop the stubs."""
        cls.s.close()
        rclpy.shutdown()

    def _stopped(self):
        time.sleep(0.4)
        self.assertEqual(self.s.cmds[-1], (0.0, 0.0, 0.0))

    def test_1_terrain_straight(self):
        """Terrain gait, 2.04 m in a straight line, normal gait."""
        s = self.s
        s.reset(0.05, 0.10, 0.5)
        res = s.call(s.terrain, CrossTerrain.Goal(
            route=[_pose(0.0, 0.0), _pose(2.04, 0.0)]))
        self.assertIsNotNone(res, 'no result')
        self.assertTrue(res.success, res.error)
        self.assertTrue(res.engaged)
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_TERRAIN,
                                   SetGait.Request.GAIT_NORMAL])
        self.assertAlmostEqual(s.x, 2.04, delta=0.05)
        self.assertAlmostEqual(s.y, 0.0, delta=0.05)
        walking = [c for c in s.cmds if c[0] > 0.0]
        self.assertTrue(walking)
        self.assertTrue(all(abs(c[0] - 0.10) < 1e-6 and c[1] == 0.0
                            and abs(c[2]) <= 0.1 + 1e-6 for c in walking))
        self.assertEqual(s.slam_toggles, 0)
        self._stopped()

    def test_2_terrain_with_a_turn(self):
        """In, a left turn at the terrain cell's centre, out."""
        s = self.s
        s.reset()
        res = s.call(s.terrain, CrossTerrain.Goal(
            route=[_pose(0.0, 0.0), _pose(1.02, 0.0), _pose(1.02, 1.02)]))
        self.assertIsNotNone(res, 'no result')
        self.assertTrue(res.success, res.error)
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_TERRAIN,
                                   SetGait.Request.GAIT_NORMAL])
        self.assertAlmostEqual(s.x, 1.02, delta=0.06)
        self.assertAlmostEqual(s.y, 1.02, delta=0.06)
        self.assertAlmostEqual(s.yaw, math.pi / 2, delta=0.1)
        self._stopped()

    def test_2b_terrain_stops_before_a_wall(self):
        """A wall 1.26 m ahead of a 1.02 m crossing: stopped, not walked."""
        s = self.s
        s.reset()
        s.covered_msgs.clear()
        s.scan_wall_x = 1.26
        s.wall_x = 1.26 - 0.285         # where the nose would meet it
        res = s.call(s.terrain, CrossTerrain.Goal(
            route=[_pose(0.0, 0.0), _pose(1.02, 0.0)]))
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'wall ahead')
        self.assertLess(s.x, 0.15, 'walked on towards the wall')
        self.assertFalse(any(s.covered_msgs), 'wall reported as a cover')
        self._stopped()

    def test_3_curtain(self):
        """Pushed straight through in the terrain gait, which is kept."""
        s = self.s
        s.reset(0.0, 0.05, 0.2)
        res = s.call(s.curtain, PushCurtain.Goal(
            start_pose=_pose(0.0, 0.0), push_distance_m=1.02))
        self.assertIsNotNone(res, 'no result')
        self.assertTrue(res.success, res.error)
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_TERRAIN])
        walking = [c for c in s.cmds if c[0] > 0.0]
        self.assertTrue(all(abs(c[0] - 0.10) < 1e-6 for c in walking))
        self.assertAlmostEqual(s.x, 1.02, delta=0.05)
        self.assertAlmostEqual(s.y, 0.0, delta=0.05)
        self._stopped()

    def test_4_wall_taken_for_a_curtain(self):
        """No progress: back off and fail, without pushing on."""
        s = self.s
        s.reset()
        s.wall_x = 0.30
        res = s.call(s.curtain, PushCurtain.Goal(
            start_pose=_pose(0.0, 0.0), push_distance_m=1.02))
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'no progress')
        self.assertAlmostEqual(s.x, 0.20, delta=0.04)
        self._stopped()

    def test_5_lidar_covered_and_cleared(self):
        """Reported, SLAM paused, arcs both ways, clear, SLAM resumed."""
        s = self.s
        s.reset()
        s.covered_msgs.clear()
        s.scan_covered = True
        end = time.monotonic() + 5.0
        while True not in s.covered_msgs and time.monotonic() < end:
            time.sleep(0.05)
        self.assertIn(True, s.covered_msgs, 'covered lidar not reported')
        s.turned, s.uncover_after_turn = 0.0, 2.0
        s.yaws.clear()
        res = s.call(s.lidar, ClearLidar.Goal())
        self.assertIsNotNone(res, 'no result')
        self.assertTrue(res.success, res.error)
        self.assertEqual(s.slam_toggles, 2)
        self.assertFalse(s.slam_paused)
        self.assertGreater(max(s.yaws), 0.7)
        self.assertLess(min(s.yaws), 0.6)
        self.assertLess(max(abs(y) for y in s.yaws), 0.8 + 0.1)
        self.assertTrue(all(c[0] == 0.0 and c[1] == 0.0 for c in s.cmds))
        self.assertFalse(s.covered_msgs[-1])
        self._stopped()

    def test_6_lidar_stays_covered(self):
        """Gives up after the timeout and leaves SLAM paused."""
        s = self.s
        s.reset()
        s.scan_covered = True
        time.sleep(1.5)
        res = s.call(s.lidar, ClearLidar.Goal(timeout_s=8.0))
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'lidar still covered')
        self.assertEqual(s.slam_toggles, 1)
        self.assertTrue(s.slam_paused)
        self.assertLess(min(s.yaws), -0.6)
        self._stopped()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """The node exits cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
