"""
locomotion_manager: a stuck turn is replaced by a step into free space.

The manager runs with robot output on (to a test topic). A probe plays the
robot: the IMU heading never changes (the turn is blocked), the scan shows a
wall 0.34 m behind the body centre, and the odometry moves with the
manager's own linear output. The velocity source asks for a turn on the
spot at 0.4 rad/s.

1. EXPLORING: within 3 s the output becomes a forward step at the escape
   speed with no turn; after 0.2 m it ends and the turn command flows again.
2. ON_TERRAIN: the same stuck turn gives no step.
3. EXPLORING with a keepout mask over the robot's front and walls at both
   sides (run2 of 25 Nov): the step goes back, not forward into the keepout.
"""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
from lite3_mission_nav_common import contract_qos
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import StaticTransformBroadcaster

ROBOT_TOPIC = '/test/unstick/cmd_vel'
WALL_BEHIND_M = 0.34
ESCAPE_MPS = 0.1


@pytest.mark.rostest
def generate_test_description():
    """Launch locomotion_manager with output on."""
    config = os.path.join(get_package_share_directory('lite3_locomotion'),
                          'config', 'locomotion.yaml')
    manager = launch_ros.actions.Node(
        package='lite3_locomotion', executable='locomotion_manager_node',
        parameters=[config, {'robot_output_enabled': True,
                             'robot_cmd_topic': ROBOT_TOPIC,
                             'gait_cmd_topic': '/test/unstick/simple_cmd',
                             # No arena pose here, so the start-cell rule
                             # (test_start_no_reverse.py) would refuse the
                             # backward escape step of scenario 3.
                             'start_no_reverse': False}],
        output='screen')
    return launch.LaunchDescription([
        manager, launch_testing.actions.ReadyToTest()])


def side_walls_scan(stamp) -> LaserScan:
    """360-beam scan in base_footprint with walls 0.3 m to each side."""
    msg = wall_scan(stamp)
    ranges = []
    for i in range(len(msg.ranges)):
        s = math.sin(msg.angle_min + i * msg.angle_increment)
        ranges.append(0.3 / abs(s) if abs(s) > 0.05 and 0.3 / abs(s) < 10.0
                      else float('inf'))
    msg.ranges = ranges
    return msg


def wall_scan(stamp) -> LaserScan:
    """360-beam scan in base_footprint with a wall behind the body."""
    msg = LaserScan()
    msg.header.frame_id = 'base_footprint'
    msg.header.stamp = stamp
    n = 360
    msg.angle_min = -math.pi
    msg.angle_increment = 2.0 * math.pi / n
    msg.angle_max = msg.angle_min + msg.angle_increment * (n - 1)
    msg.range_min, msg.range_max = 0.05, 10.0
    ranges = []
    for i in range(n):
        c = math.cos(msg.angle_min + i * msg.angle_increment)
        ranges.append(-WALL_BEHIND_M / c if c < -0.05 and
                      -WALL_BEHIND_M / c < 10.0 else float('inf'))
    msg.ranges = ranges
    return msg


class TestUnstickNode(unittest.TestCase):
    """Escape step in and out of the navigation states."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        n = cls.node = rclpy.create_node('unstick_probe')
        cls.out = []            # (time, vx, vy, wz)
        cls.x = cls.y = 0.0
        n.create_subscription(Twist, ROBOT_TOPIC, cls._on_out, 50)
        cls.cmd = n.create_publisher(Twist, '/cmd_vel/mux', 10)
        cls.odom = n.create_publisher(Odometry, '/mission_nav/odom',
                                      qos_profile_sensor_data)
        cls.imu = n.create_publisher(Imu, '/imu/data',
                                     qos_profile_sensor_data)
        cls.scan = n.create_publisher(LaserScan, '/mission_nav/scan',
                                      qos_profile_sensor_data)
        cls.state = n.create_publisher(MissionState, '/mission/state',
                                       contract_qos.MISSION_STATE)
        cls.mask = n.create_publisher(OccupancyGrid,
                                      '/mission_nav/keepout_mask',
                                      contract_qos.LATCHED)
        cls.tf = StaticTransformBroadcaster(n)
        cls.scan_fn = staticmethod(wall_scan)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_out(cls, m: Twist) -> None:
        cls.out.append((time.monotonic(), m.linear.x, m.linear.y,
                        m.angular.z))
        # The robot moves with the linear output (20 Hz); it cannot turn.
        cls.x += m.linear.x * 0.05
        cls.y += m.linear.y * 0.05

    def _drive(self, state: int, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = self.node.get_clock().now().to_msg()
            self.state.publish(MissionState(state=state))
            cmd = Twist()
            cmd.angular.z = 0.4
            self.cmd.publish(cmd)
            imu = Imu()
            imu.header.stamp = now
            imu.orientation.w = 1.0
            self.imu.publish(imu)
            odom = Odometry()
            odom.header.stamp = now
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            self.odom.publish(odom)
            self.scan.publish(self.scan_fn(now))
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_1_step_forward_then_resume(self):
        """A blocked turn while exploring: a forward step, then the turn."""
        t0 = time.monotonic()
        self._drive(MissionState.STATE_EXPLORING, 8.0)
        steps = [o for o in self.out if o[0] >= t0 and o[1] > 0.05]
        self.assertTrue(steps, 'no forward step')
        first = steps[0]
        self.assertLess(first[0] - t0, 3.5, 'step came too late')
        self.assertAlmostEqual(first[1], ESCAPE_MPS, places=3)
        self.assertEqual((first[2], first[3]), (0.0, 0.0))
        self.assertGreater(self.x, 0.17)
        self.assertLess(self.x, 0.3)
        # After the step: the turn command again, no more stepping.
        last = [o for o in self.out if o[0] > steps[-1][0]]
        self.assertTrue(any(abs(o[3] - 0.4) < 1e-6 for o in last),
                        'turn command did not resume')
        self.assertTrue(all(o[1] == 0.0 for o in last))

    def test_2_no_step_on_terrain(self):
        """The same stuck turn on terrain gives no step."""
        self._drive(MissionState.STATE_ON_TERRAIN, 2.0)
        t0 = time.monotonic()
        self._drive(MissionState.STATE_ON_TERRAIN, 5.0)
        self.assertFalse([o for o in self.out if o[0] >= t0 and o[1] != 0.0])

    def test_3_back_out_of_a_keepout_ahead(self):
        """Keepout over the front, walls at the sides: a step back."""
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'map', 'base_footprint'
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.05
        grid.info.width, grid.info.height = 20, 24       # 1.0 x 1.2 m
        grid.info.origin.position.x, grid.info.origin.position.y = 0.25, -0.6
        grid.info.origin.orientation.w = 1.0
        grid.data = [100] * (20 * 24)
        self.mask.publish(grid)
        type(self).scan_fn = staticmethod(side_walls_scan)
        x0 = type(self).x
        t0 = time.monotonic()
        self._drive(MissionState.STATE_EXPLORING, 6.0)
        moves = [o for o in self.out if o[0] >= t0 and o[1] != 0.0]
        self.assertTrue(moves, 'no step')
        self.assertTrue(all(o[1] < 0.0 for o in moves),
                        'stepped forward into the keepout')
        self.assertAlmostEqual(moves[0][1], -ESCAPE_MPS, places=3)
        self.assertLess(type(self).x, x0 - 0.15)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
