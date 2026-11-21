"""
Mission control service-call timeouts (AGENTS.md 9).

Mission control runs alone against stand-ins. The first Nav2 start-up call
replies late (after STARTUP_DELAY_S): mission control must warn, keep
waiting without a reset, refuse start meanwhile, and start once Nav2 is up.
After start, every next_goal call hangs, so mission control must drop each
call at next_goal_timeout_s and fault to PAUSED after next_goal_wait_s,
instead of standing in EXPLORING for ever. Timeouts are shortened by
parameter overrides.
"""

import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import MissionState
from lite3_mission_nav_interfaces.srv import NextGoal
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

S = MissionState
STARTUP = ManageLifecycleNodes.Request.STARTUP
OVERRIDES = {'nav2_manage_timeout_s': 1.0, 'nav2_startup_retry_s': 1.0,
             'next_goal_timeout_s': 1.0, 'next_goal_wait_s': 3.0}
HANG_S = 60.0                   # a stand-in "never" replies within the test
STARTUP_DELAY_S = 4.0           # first Nav2 start-up reply, over the timeout


def _share(*p):
    return os.path.join(get_package_share_directory('lite3_mission'), *p)


@pytest.mark.rostest
def generate_test_description():
    """Launch mission control and static TF."""
    arena_yaml = os.path.join(get_package_share_directory('lite3_bringup'),
                              'config', 'arena.yaml')
    tf = [('map', 'arena'), ('map', 'base_footprint')]
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='lite3_mission', executable='mission_control_node',
            parameters=[_share('config', 'mission_nav.yaml'),
                        {'arena_yaml_path': arena_yaml}, OVERRIDES],
            output='screen'),
        *[launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'tf_{child}',
            arguments=['--frame-id', parent, '--child-frame-id', child])
          for parent, child in tf],
        launch_testing.actions.ReadyToTest(),
    ])


class Stubs:
    """Exploration and Nav2 stand-ins whose services can hang."""

    def __init__(self) -> None:
        self.node = rclpy.create_node('p3_timeout_stubs')
        cb = ReentrantCallbackGroup()
        n = self.node
        self.states = []
        self.manage_calls = []
        self.next_goal_calls = 0
        self.release = threading.Event()
        state_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(MissionState, '/mission/state',
                              lambda m: self.states.append(m.state),
                              state_qos, callback_group=cb)
        n.create_service(NextGoal, '/mission_nav/next_goal', self._next,
                         callback_group=cb)
        n.create_service(ManageLifecycleNodes,
                         '/lifecycle_manager_navigation/manage_nodes',
                         self._manage, callback_group=cb)
        ActionServer(n, NavigateToPose, '/navigate_to_pose',
                     lambda h: NavigateToPose.Result(), callback_group=cb)
        self.start = n.create_client(Trigger, '/mission_nav/start',
                                     callback_group=cb)
        # Hanging callbacks each hold a thread: leave plenty spare.
        self.executor = MultiThreadedExecutor(num_threads=24)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self) -> None:
        """Release hanging callbacks, stop spinning, destroy the node."""
        self.release.set()
        self.executor.shutdown()
        self.node.destroy_node()

    def _next(self, req, res):
        self.next_goal_calls += 1
        self.release.wait(HANG_S)        # never replies in time
        res.kind = NextGoal.Response.KIND_WAIT
        return res

    def _manage(self, req, res):
        self.manage_calls.append(req.command)
        if len(self.manage_calls) == 1:   # the first start-up is slow
            self.release.wait(STARTUP_DELAY_S)
        res.success = True
        return res

    def call_start(self, timeout=5.0):
        """Call the start service; return the response or None."""
        if not self.start.wait_for_service(timeout_sec=timeout):
            return None
        fut = self.start.call_async(Trigger.Request())
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.result()

    def wait(self, pred, timeout=10.0) -> bool:
        """Wait until pred() is true."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.05)
        return False


class TestTimeouts(unittest.TestCase):
    """Hanging service calls must not stall mission control."""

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

    def test_hanging_calls(self, proc_info):
        """A slow start-up is waited for, not reset; hung next_goal faults."""
        s = self.s
        self.assertTrue(s.wait(lambda: S.STATE_PAUSED in s.states))
        self.assertTrue(s.wait(lambda: s.manage_calls[:1] == [STARTUP],
                               timeout=20.0))
        res = s.call_start()                      # start-up still pending
        self.assertTrue(res is not None and not res.success)
        ok = False
        end = time.monotonic() + 20.0
        while not ok and time.monotonic() < end:
            res = s.call_start()
            ok = res is not None and res.success
            if not ok:
                time.sleep(0.5)
        self.assertTrue(ok, 'start refused after the slow Nav2 start-up')
        self.assertEqual(s.manage_calls, [STARTUP],
                         'Nav2 was reset or restarted during a slow start-up')
        self.assertTrue(s.wait(lambda: S.STATE_EXPLORING in s.states))
        explore_at = s.states.index(S.STATE_EXPLORING)
        self.assertTrue(
            s.wait(lambda: S.STATE_PAUSED in s.states[explore_at:],
                   timeout=15.0),
            f'no fault after hanging next_goal calls; states {s.states}')
        self.assertGreaterEqual(s.next_goal_calls, 2,
                                'timed-out next_goal calls were not retried')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has shut down."""

    def test_exit_codes(self, proc_info):
        """Every node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
