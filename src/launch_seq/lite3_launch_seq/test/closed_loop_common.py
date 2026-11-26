"""
Shared launch and probe for the P2 closed-loop tests (not a test itself).

Chain under test, as on the robot:
  align_node -> /launch_seq/cmd_vel -> locomotion_manager gate (LAUNCH_ALIGN
  only) -> /cmd_vel/launch -> twist_mux -> locomotion_manager -> robot
mission_nav's packages run unchanged with their shipped config; the robot
output goes to a test topic that the simulated robot (sim_robot.py) follows.
"""

import json
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import launch
from launch.actions import ExecuteProcess
import launch_ros.actions
import launch_testing.actions
from lite3_interfaces.msg import LaunchStatus, MissionState
from lite3_launch_seq import contract_qos
import rclpy
from std_msgs.msg import Bool, Float64, String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_robot  # noqa: E402

ROBOT_TOPIC = '/launchtest/cmd_vel'
CONFIG = os.path.join(get_package_share_directory('lite3_launch_seq'),
                      'config', 'launch_seq.yaml')
S = MissionState
L = LaunchStatus
SIM_DEFAULTS = {'bearing_deg': 0.0, 'ball_radius': 20.0, 'hide_ball': False,
                'delay': 0.15, 'min_rate': 0.05, 'gyro_bias': 0.0}


def _loco(name):
    return os.path.join(get_package_share_directory('lite3_locomotion'),
                        'config', name)


def chain(align_overrides=None):
    """Launch description: align_node, twist_mux, manager, sim robot."""
    mux = launch_ros.actions.Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        parameters=[_loco('twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel/mux')], output='screen')
    manager = launch_ros.actions.Node(
        package='lite3_locomotion', executable='locomotion_manager_node',
        parameters=[_loco('locomotion.yaml'),
                    {'robot_output_enabled': True,
                     'robot_cmd_topic': ROBOT_TOPIC,
                     'gait_cmd_topic': '/launchtest/simple_cmd'}],
        output='screen')
    align = launch_ros.actions.Node(
        package='lite3_launch_seq', executable='align_node',
        name='align_node', parameters=[CONFIG] + (
            [align_overrides] if align_overrides else []), output='screen')
    sim = ExecuteProcess(
        cmd=[sys.executable, os.path.join(HERE, 'sim_robot.py'),
             '--robot-topic', ROBOT_TOPIC], output='screen')
    return launch.LaunchDescription([
        mux, manager, align, sim, launch_testing.actions.ReadyToTest()])


class Probe:
    """Mixin for unittest.TestCase: drives the chain and records it."""

    @classmethod
    def setUpClass(cls):
        """Create the probe node."""
        rclpy.init()
        n = cls.node = rclpy.create_node('closed_loop_probe')
        cls.status, cls.robot, cls.yaw = [], [], [0.0]
        n.create_subscription(L, '/launch_seq/status',
                              lambda m: cls.status.append((time.monotonic(),
                                                           m)),
                              contract_qos.LAUNCH_STATUS)
        n.create_subscription(Twist, ROBOT_TOPIC,
                              lambda m: cls.robot.append((time.monotonic(),
                                                          m)), 10)
        n.create_subscription(Float64, '/sim/yaw_deg',
                              lambda m: cls.yaw.__setitem__(0, m.data), 10)
        cls.pub_state = n.create_publisher(MissionState, '/mission/state',
                                           contract_qos.MISSION_STATE)
        cls.pub_lock = n.create_publisher(Bool, '/mission_nav/pause', 10)
        cls.pub_reset = n.create_publisher(String, '/sim/reset', 10)
        cls.next_lock = 0.0

    @classmethod
    def tearDownClass(cls):
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin(self, seconds, until=None):
        """Spin, keeping the pause lock released; stop early on until()."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if time.monotonic() >= self.next_lock:
                self.pub_lock.publish(Bool(data=False))
                type(self).next_lock = time.monotonic() + 0.5
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if until is not None and until():
                return True
        return False

    def _state(self, s):
        m = MissionState()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.state = s
        self.pub_state.publish(m)

    def _start(self, **sim):
        """Leave LAUNCH_ALIGN, reset the sim, settle, enter; return t0."""
        self._state(S.STATE_FINISHING)
        self._spin(1.5)
        full = dict(SIM_DEFAULTS, **sim)   # every scenario sets everything
        self.pub_reset.publish(String(data=json.dumps(full)))
        self._spin(1.5)
        self.status.clear()
        self.robot.clear()
        self._state(S.STATE_LAUNCH_ALIGN)
        return time.monotonic()

    def _latest(self):
        return self.status[-1][1].status if self.status else None

    def _ball_x(self, bearing_deg):
        return 320.0 - (bearing_deg - self.yaw[0]) / sim_robot.DEG_PER_PX
