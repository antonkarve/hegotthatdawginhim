"""
P4 G8: stairs_behaviour against stand-ins, with the ToF.

Stand-ins for the ToF, IMU, set_gait and slam_toolbox's pause service and
parameter. The node runs with tof_enabled true: the robot has no ToF for
the challenge and locomotion.yaml switches it off (P4-D14, 2026-11-25);
this file keeps the ToF path tested, and test_p4_stairs_behaviour_notof.py
tests the crossing as configured.

Scenario 1: a step ahead, the crossing climbs, then the ToF sees level
floor: success, gaits stairs then normal, SLAM paused then resumed.
Scenario 2: the IMU pitch jumps during the climb: abort, zero velocity, no
normal gait (the AI state is kept, P4-D5).
Scenario 3: the lidar slice shows a wall where the ToF sees the rise: abort
before any gait request (P4-D9).
"""

import array
import math
import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_locomotion.core.tof_geometry import Box, cast, ToFMount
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
from sensor_msgs.msg import Image, Imu, LaserScan
from slam_toolbox.srv import Pause

MOUNT = ToFMount(xyz=(0.30, 0.0, -0.05), pitch=0.70)   # locomotion.yaml
BASE_H = 0.30
STEP = cast(MOUNT, 0.0, 0.0, BASE_H, [Box(0.75, 3.0, -2.0, 2.0, 0.15)])
FLAT = cast(MOUNT, 0.0, 0.0, BASE_H)
CLIMB_BEFORE_FLAT_S = 5.0     # after the gait request: settle 2.5 s, then climb
TILT_S = (3.0, 4.5)           # the body is tilted on the steps in this window
RISE_X = 0.75                 # the step of STEP
NEXT_RISER_X = 1.03           # what the slice shows of real stairs


@pytest.mark.rostest
def generate_test_description():
    """Launch stairs_behaviour with its package config."""
    config = os.path.join(get_package_share_directory('lite3_locomotion'),
                          'config', 'locomotion.yaml')
    node = launch_ros.actions.Node(
        package='lite3_locomotion', executable='stairs_behaviour_node',
        parameters=[config, {'tof_enabled': True}], output='screen')
    return launch.LaunchDescription([node,
                                     launch_testing.actions.ReadyToTest()])


class Stubs:
    """Sensors and services around stairs_behaviour."""

    def __init__(self):
        n = self.node = rclpy.create_node('p4_stairs_stubs')
        cb = ReentrantCallbackGroup()
        self.gaits = []
        self.slam_paused = False
        self.slam_toggles = 0
        self.pitch = 0.0
        self.auto_tilt = True
        self.climb_since = None
        self.cmds = []
        self.scan_x = NEXT_RISER_X
        self.scan_pub = n.create_publisher(LaserScan, '/mission_nav/scan',
                                           qos_profile_sensor_data)
        self.tof_pub = n.create_publisher(Image, '/mission_nav/tof',
                                          qos_profile_sensor_data)
        self.imu_pub = n.create_publisher(Imu, '/imu/data',
                                          qos_profile_sensor_data)
        n.create_service(SetGait, '/mission_nav/set_gait', self._gait,
                         callback_group=cb)
        n.create_service(Pause, '/slam_toolbox/pause_new_measurements',
                         self._pause, callback_group=cb)
        n.create_service(GetParameters, '/slam_toolbox/get_parameters',
                         self._params, callback_group=cb)
        n.create_subscription(Twist, '/cmd_vel/behaviour',
                              lambda m: self.cmds.append(
                                  (m.linear.x, m.angular.z)), 50,
                              callback_group=cb)
        self.client = ActionClient(n, CrossStairs, '/mission_nav/cross_stairs',
                                   callback_group=cb)
        n.create_timer(0.05, self._publish, callback_group=cb)
        self.ex = MultiThreadedExecutor(num_threads=4)
        self.ex.add_node(n)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()

    def close(self):
        """Stop spinning."""
        self.ex.shutdown()
        self.node.destroy_node()

    def _gait(self, req, res):
        self.gaits.append(req.gait)
        if req.gait == SetGait.Request.GAIT_STAIRS:
            self.climb_since = time.monotonic()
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

    def _publish(self):
        climbing = self.climb_since is not None and \
            time.monotonic() - self.climb_since > CLIMB_BEFORE_FLAT_S
        ranges = FLAT if climbing else STEP
        pitch = self.pitch
        if self.auto_tilt and self.climb_since is not None and \
                TILT_S[0] < time.monotonic() - self.climb_since < TILT_S[1]:
            pitch = 0.3
        img = Image()
        img.header.stamp = self.node.get_clock().now().to_msg()
        img.height = img.width = 8
        img.encoding = '32FC1'
        img.step = 32
        img.data = array.array('f', ranges).tobytes()
        self.tof_pub.publish(img)
        scan = LaserScan()
        scan.header.stamp = img.header.stamp
        scan.header.frame_id = 'base_footprint'
        scan.angle_min, scan.angle_increment = -math.pi, math.radians(0.5)
        scan.range_min, scan.range_max = 0.45, 12.0
        n = 720
        scan.angle_max = scan.angle_min + (n - 1) * scan.angle_increment
        # A surface across the robot's path at scan_x, 1 m wide.
        scan.ranges = [
            self.scan_x / math.cos(a) if abs(a) < math.atan2(0.5, self.scan_x)
            else math.inf
            for a in (scan.angle_min + i * scan.angle_increment
                      for i in range(n))]
        self.scan_pub.publish(scan)
        imu = Imu()
        imu.orientation.y = math.sin(pitch / 2)
        imu.orientation.w = math.cos(pitch / 2)
        self.imu_pub.publish(imu)

    def cross(self, timeout=40.0):
        """Send a goal and return its result (or None on timeout)."""
        if not self.client.wait_for_server(timeout_sec=10.0):
            return None
        fut = self.client.send_goal_async(CrossStairs.Goal())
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
    """Success and abort against stand-ins."""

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

    def test_1_success(self):
        """Line up, stairs gait and SLAM pause, climb, normal gait, resume."""
        s = self.s
        res = s.cross()
        self.assertIsNotNone(res, 'no result')
        self.assertTrue(res.success, res.error)
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_STAIRS,
                                   SetGait.Request.GAIT_NORMAL])
        self.assertEqual(s.slam_toggles, 2)
        self.assertFalse(s.slam_paused)
        self.assertTrue(any(abs(vx - 0.1) < 1e-6 for vx, _ in s.cmds),
                        'no climb command')
        time.sleep(0.3)
        self.assertEqual(s.cmds[-1], (0.0, 0.0))

    def test_2_abort_on_pitch(self):
        """Pitch over the abort limit while climbing: stop, keep AI."""
        s = self.s
        s.gaits.clear()
        s.auto_tilt = False
        s.climb_since = None
        s.slam_paused = False

        def tilt():
            while s.climb_since is None:
                time.sleep(0.02)
            time.sleep(3.5)                 # climbing by now
            s.pitch = 1.0
        threading.Thread(target=tilt, daemon=True).start()
        res = s.cross()
        s.pitch = 0.0
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertIn('pitch', res.error)
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_STAIRS])
        time.sleep(0.3)
        self.assertEqual(s.cmds[-1], (0.0, 0.0))

    def test_3_wall_is_not_climbed(self):
        """A wall in the slice at the rise: abort before any gait request."""
        s = self.s
        s.gaits.clear()
        s.cmds.clear()
        s.pitch, s.climb_since = 0.0, None
        s.scan_x = RISE_X + 0.01
        time.sleep(0.5)
        res = s.cross()
        s.scan_x = NEXT_RISER_X
        self.assertIsNotNone(res, 'no result')
        self.assertFalse(res.success)
        self.assertEqual(res.error, 'wall ahead, not a step')
        self.assertEqual(s.gaits, [])
        self.assertTrue(all(vx == 0.0 for vx, _ in s.cmds))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """stairs_behaviour exits cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
