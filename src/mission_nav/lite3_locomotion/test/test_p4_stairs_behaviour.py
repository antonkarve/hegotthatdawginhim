"""
P4 G8: stairs_behaviour against stand-ins (crossing without the ToF, P4-D14).

The robot has no ToF sensor (owner, 2026-11-25: no longer part of the
project); the cases for the ToF path that were in this file until then
are gone with it. The node runs on locomotion.yaml (tof_enabled false):
line-up on the map pose, step or wall by the lidar slice, exit by body
pitch. Stand-ins: a
robot that obeys /cmd_vel/behaviour and publishes its pose as TF map ->
base_footprint, the scan, the IMU, set_gait and slam_toolbox's pause.

1. A step (nothing in the slice nearer than the third riser at 0.91 m):
   the robot moves onto the line-up point and squares up, switches to the
   stairs gait, climbs; the body tilts up, is level on the platform, tilts
   down, is level again; only then the crossing ends, with the normal gait
   and SLAM resumed.
2. A wall at the cell side (0.51 m): abort before any gait request.
3. No scan: abort after the confirm time, before any gait request.
4. Pitch over the abort limit while climbing: stop, stairs gait kept.
"""

import math
import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_mission_nav_interfaces.action import CrossStairs
from lite3_mission_nav_interfaces.srv import SetGait
import pytest
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from slam_toolbox.srv import Pause
from tf2_ros import TransformBroadcaster

DT = 0.02
THIRD_RISER_M = 0.91        # what the 0.35-0.50 m slice shows of the stairs
WALL_M = 0.51               # a wall at the stairs cell's side
# Body pitch after the stairs gait request (s from, s to, rad): gait settle
# 2.5 s, then up, platform, down. Nose up is negative (fake_robot.py).
PROFILE = ((3.5, 6.0, -0.35), (6.0, 7.5, 0.0), (7.5, 10.0, 0.35))
DOWN_ENDS_S = 10.0


@pytest.mark.rostest
def generate_test_description():
    """Launch stairs_behaviour with its package config (no ToF)."""
    config = os.path.join(get_package_share_directory('lite3_locomotion'),
                          'config', 'locomotion.yaml')
    node = launch_ros.actions.Node(
        package='lite3_locomotion', executable='stairs_behaviour_node',
        parameters=[config], output='screen')
    return launch.LaunchDescription([node,
                                     launch_testing.actions.ReadyToTest()])


class Stubs:
    """A robot that obeys the behaviour, its sensors and services."""

    def __init__(self):
        n = self.node = rclpy.create_node('p4_stairs_stubs')
        cb = ReentrantCallbackGroup()
        self.x = self.y = self.yaw = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.cmds = []
        self.gaits, self.gait_times = [], []
        self.slam_paused = False
        self.slam_toggles = 0
        self.scan_x = THIRD_RISER_M     # None: no scan is published
        self.pitch_override = None
        self.use_profile = True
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
        self.client = ActionClient(n, CrossStairs, '/mission_nav/cross_stairs',
                                   callback_group=cb)
        n.create_timer(DT, self._step, callback_group=cb)
        n.create_timer(0.05, self._sensors, callback_group=cb)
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
        self.cmds, self.gaits, self.gait_times = [], [], []
        self.slam_paused, self.slam_toggles = False, 0
        self.scan_x, self.pitch_override = THIRD_RISER_M, None
        self.use_profile = True
        time.sleep(0.5)

    def _on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)
        self.cmds.append(self.cmd)

    def _step(self):
        vx, vy, wz = self.cmd
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * vx - s * vy) * DT
        self.y += (s * vx + c * vy) * DT
        self.yaw += wz * DT
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_footprint'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z = math.sin(self.yaw / 2)
        t.transform.rotation.w = math.cos(self.yaw / 2)
        self.tf.sendTransform(t)

    def pitch(self):
        """Return the body pitch now."""
        if self.pitch_override is not None:
            return self.pitch_override
        if not self.use_profile or SetGait.Request.GAIT_STAIRS not in \
                self.gaits:
            return 0.0
        since = time.monotonic() - self.gait_times[
            self.gaits.index(SetGait.Request.GAIT_STAIRS)]
        for t0, t1, value in PROFILE:
            if t0 <= since < t1:
                return value
        return 0.0

    def _sensors(self):
        stamp = self.node.get_clock().now().to_msg()
        if self.scan_x is not None:
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = 'base_footprint'
            scan.angle_min, scan.angle_increment = -math.pi, math.radians(0.5)
            scan.range_min, scan.range_max = 0.45, 12.0
            scan.angle_max = scan.angle_min + 719 * scan.angle_increment
            # A surface across the robot's path at scan_x, 1 m wide.
            scan.ranges = [
                self.scan_x / math.cos(a)
                if abs(a) < math.atan2(0.5, self.scan_x) else math.inf
                for a in (scan.angle_min + i * scan.angle_increment
                          for i in range(720))]
            self.scan_pub.publish(scan)
        pitch = self.pitch()
        imu = Imu()
        imu.header.stamp = stamp
        # Pitch about y; the heading the behaviour holds is the IMU's yaw.
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(self.yaw / 2), math.sin(self.yaw / 2)
        imu.orientation.x, imu.orientation.y = -sp * sy, sp * cy
        imu.orientation.z, imu.orientation.w = cp * sy, cp * cy
        self.imu_pub.publish(imu)

    def _gait(self, req, res):
        self.gaits.append(req.gait)
        self.gait_times.append(time.monotonic())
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

    def cross(self, timeout=60.0):
        """Cross from the line-up point (0, 0) along +x; return the result."""
        if not self.client.wait_for_server(timeout_sec=10.0):
            return None
        goal = CrossStairs.Goal()
        goal.lineup_pose.header.frame_id = 'map'
        goal.lineup_pose.pose.orientation.w = 1.0
        goal.crossing_heading = 0.0
        fut = self.client.send_goal_async(goal)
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


class TestStairsBehaviour(unittest.TestCase):
    """Success and aborts against stand-ins."""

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
        time.sleep(0.3)
        self.assertEqual(self.s.cmds[-1], (0.0, 0.0, 0.0))

    def test_1_success(self):
        """Line up on the map pose, climb, end after the descent only."""
        s = self.s
        s.reset(-0.06, 0.08, 0.3)
        res = s.cross()
        self.assertIsNotNone(res, 'no result')
        self.assertTrue(res.success, res.error)
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_STAIRS,
                                   SetGait.Request.GAIT_NORMAL])
        self.assertEqual(s.slam_toggles, 2)
        self.assertFalse(s.slam_paused)
        # On the line-up point and square before the gait changed.
        first_climb = next(i for i, c in enumerate(s.cmds)
                           if abs(c[0] - 0.1) < 1e-6)
        self.assertTrue(first_climb > 0)
        # Not ended on the platform: the normal gait comes after the
        # descent, the level frames and the walk clear of the stairs.
        self.assertGreater(s.gait_times[1] - s.gait_times[0],
                           DOWN_ENDS_S + 0.5)
        # Sideways: within the line-up tolerance (0.03 m) plus what the
        # squaring tolerance (0.03 rad) adds over the metre walked here.
        self.assertAlmostEqual(s.y, 0.0, delta=0.08)
        self.assertAlmostEqual(s.yaw, 0.0, delta=0.05)
        self._stopped()

    def test_2_wall_is_not_climbed(self):
        """A wall at the cell side: abort before any gait request."""
        s = self.s
        s.reset()
        s.scan_x = WALL_M
        time.sleep(0.5)
        res = s.cross()
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'wall ahead, not a step')
        self.assertFalse(res.engaged)
        self.assertEqual(s.gaits, [])
        self.assertTrue(all(c[0] < 0.1 - 1e-6 for c in s.cmds))
        self._stopped()

    def test_3_no_scan_is_not_climbed(self):
        """Without a scan the step is not confirmed: abort, no gait."""
        s = self.s
        s.reset()
        s.scan_x = None
        time.sleep(1.5)                     # the last scan grows stale
        res = s.cross()
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'no scan to confirm the step')
        self.assertEqual(s.gaits, [])
        self._stopped()

    def test_4_abort_on_pitch(self):
        """Pitch over the abort limit while climbing: stop, keep the gait."""
        s = self.s
        s.reset()
        s.use_profile = False

        def tilt():
            while not s.gaits:
                time.sleep(0.02)
            time.sleep(3.5)                 # climbing by now
            s.pitch_override = 1.0
        threading.Thread(target=tilt, daemon=True).start()
        res = s.cross()
        s.pitch_override = None
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertIn('pitch', res.error)
        self.assertTrue(res.engaged)
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_STAIRS])
        self._stopped()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """The node exits cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
