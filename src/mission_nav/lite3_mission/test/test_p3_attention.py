"""
P3 G3: attention requests accepted or declined per SPEC 7.3; states published.

Mission control runs alone. The test stands in for exploration (next_goal),
Nav2 (navigate_to_pose, lifecycle manager) and perception (requests, hints);
static TF puts the robot at the arena origin.
"""

import math
import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import AttentionRequest, Hint, MissionState
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_interfaces.srv import NextGoal
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ManageLifecycleNodes
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header
from std_srvs.srv import Trigger

PITCH = 1.02
S = MissionState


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
                        {'arena_yaml_path': arena_yaml}],
            output='screen'),
        *[launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'tf_{child}',
            arguments=['--frame-id', parent, '--child-frame-id', child])
          for parent, child in tf],
        launch_testing.actions.ReadyToTest(),
    ])


class Stubs:
    """Exploration, Nav2 and perception stand-ins in one node."""

    def __init__(self) -> None:
        self.node = rclpy.create_node('p3_attention_stubs')
        cb = ReentrantCallbackGroup()
        n = self.node
        self.states = []
        self.goals = []                 # (x, y, yaw) received by Nav2
        self.release = threading.Event()
        # Deeper than the contract's keep-last-1 so no change is missed when
        # several follow within milliseconds (still QoS-compatible).
        state_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(MissionState, '/mission/state',
                              lambda m: self.states.append(m.state),
                              state_qos, callback_group=cb)
        self.starts = []                # /mission/start messages
        n.create_subscription(Header, '/mission/start', self.starts.append,
                              contract_qos.LATCHED, callback_group=cb)
        n.create_service(NextGoal, '/mission_nav/next_goal', self._next,
                         callback_group=cb)
        n.create_service(ManageLifecycleNodes,
                         '/lifecycle_manager_navigation/manage_nodes',
                         self._manage, callback_group=cb)
        ActionServer(n, NavigateToPose, '/navigate_to_pose', self._execute,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self.spins = []                 # target_yaw of Spin goals received
        ActionServer(n, Spin, '/spin', self._spin,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self.attention = n.create_publisher(
            AttentionRequest, '/perception/attention', contract_qos.ATTENTION)
        self.hints = n.create_publisher(Hint, '/perception/hints',
                                        contract_qos.HINTS)
        self.start = n.create_client(Trigger, '/mission_nav/start',
                                     callback_group=cb)
        self.stop = n.create_client(Trigger, '/mission_nav/stop',
                                    callback_group=cb)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.release.set()
        self.executor.shutdown()
        self.node.destroy_node()

    def _next(self, req, res):
        res.kind = NextGoal.Response.KIND_CELL
        res.goal.header.frame_id = 'map'
        res.goal.pose.position.x = 0.5
        res.goal.pose.orientation.w = 1.0
        return res

    def _manage(self, req, res):
        res.success = True
        return res

    def _execute(self, handle):
        p = handle.request.pose.pose
        yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        self.goals.append((p.position.x, p.position.y, yaw))
        n = len(self.goals)
        while not self.release.is_set():
            if len(self.goals) > n:
                # A newer goal preempts this one, as in Nav2's
                # SimpleActionServer (accept_pending_goal aborts the old).
                handle.abort()
                return NavigateToPose.Result()
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.05)
        self.release.clear()
        handle.succeed()
        return NavigateToPose.Result()

    def _spin(self, handle):
        self.spins.append(handle.request.target_yaw)
        handle.succeed()
        return Spin.Result()

    def call(self, client, timeout=5.0):
        """Call a Trigger service; return the response or None."""
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(Trigger.Request())
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.result()

    def request(self, rid, rtype, cell, ttl=40.0, point=None, cancel=False):
        """Publish an attention request."""
        m = AttentionRequest()
        m.header.frame_id = 'arena'
        m.request_id, m.type, m.cancel = rid, rtype, cancel
        m.has_target = True
        m.cell_x, m.cell_y = cell
        if point:
            m.has_point = True
            m.point.x, m.point.y = point
        m.priority = 1
        now = self.node.get_clock().now().nanoseconds * 1e-9 + ttl
        m.expires = TimeMsg(sec=int(now), nanosec=int((now % 1) * 1e9))
        m.reason = 'test'
        self.attention.publish(m)

    def wait(self, pred, timeout=10.0) -> bool:
        """Wait until pred() is true."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.05)
        return False


class TestAttention(unittest.TestCase):
    """Scripted requests against mission control."""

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

    def test_requests(self, proc_info):
        """Accept, queue, decline, cancel and stop give the right states."""
        s = self.s
        AR = AttentionRequest
        self.assertTrue(s.wait(lambda: S.STATE_PAUSED in s.states))
        self.assertEqual(s.starts, [], 'mission start before the start call')
        ok = False
        end = time.monotonic() + 30.0
        while not ok and time.monotonic() < end:
            res = s.call(s.start)
            ok = res is not None and res.success
            if not ok:
                time.sleep(1.0)
        self.assertTrue(ok, 'start refused')
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))
        self.assertTrue(s.wait(lambda: len(s.starts) == 1))
        self.assertGreater(s.starts[0].stamp.sec, 0)
        self.assertTrue(s.wait(lambda: len(s.goals) >= 1))
        self.assertAlmostEqual(s.goals[0][0], 0.5)

        # 1: SECOND_VIEW next door: accepted, goal at the cell centre.
        s.request(1, AR.TYPE_SECOND_VIEW, (1, 0))
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_APPROACHING))
        self.assertTrue(s.wait(lambda: len(s.goals) >= 2))
        self.assertAlmostEqual(s.goals[1][0], PITCH, places=3)
        self.assertAlmostEqual(s.goals[1][1], 0.0, places=3)

        # 2: APPROACH with a point while detouring: queued.
        s.request(2, AR.TYPE_APPROACH, (0, 1), point=(0.0, 1.5))
        # 3: far away (detour estimate over 20 s): declined.
        s.request(3, AR.TYPE_SECOND_VIEW, (5, 5))
        # 4: already expired: declined.
        s.request(4, AR.TYPE_SECOND_VIEW, (0, -1), ttl=-1.0)
        time.sleep(1.0)
        self.assertEqual(s.states[-1], S.STATE_APPROACHING)
        self.assertEqual(len(s.goals), 2)

        # Detour 1 reached: EXPLORING, then queued 2 accepted.
        s.release.set()
        self.assertTrue(s.wait(lambda: len(s.goals) >= 3))
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_APPROACHING))
        gx, gy, gyaw = s.goals[2]
        self.assertAlmostEqual(gx, 0.0, places=3)
        self.assertAlmostEqual(gy, 1.1, places=3)      # 0.4 m from the point
        self.assertAlmostEqual(gyaw, math.pi / 2, places=3)
        self.assertEqual(s.states[-3:], [S.STATE_APPROACHING,
                                         S.STATE_EXPLORING,
                                         S.STATE_APPROACHING])

        # Cancel 2: back to EXPLORING.
        s.request(2, AR.TYPE_APPROACH, (0, 1), cancel=True)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))

        # A hint changes nothing.
        h = Hint()
        h.hint_id, h.kind = 7, Hint.KIND_CURTAIN
        h.near_cell_x, h.far_cell_x = 0, 1
        h.confidence = 0.9
        h.header.stamp = s.node.get_clock().now().to_msg()
        s.hints.publish(h)
        time.sleep(0.5)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)

        # Stop: PAUSED.
        res = s.call(s.stop)
        self.assertTrue(res is not None and res.success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        self.assertEqual(s.states, [S.STATE_PAUSED, S.STATE_EXPLORING,
                                    S.STATE_APPROACHING, S.STATE_EXPLORING,
                                    S.STATE_APPROACHING, S.STATE_EXPLORING,
                                    S.STATE_PAUSED])

        # A late subscriber still gets the start (latched); a restart after
        # the stop does not announce it again.
        late = []
        s.node.create_subscription(Header, '/mission/start', late.append,
                                   contract_qos.LATCHED)
        self.assertTrue(s.wait(lambda: len(late) == 1))
        self.assertEqual(late[0].stamp, s.starts[0].stamp)
        res = s.call(s.start)
        self.assertTrue(res is not None and res.success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))
        time.sleep(1.0)
        self.assertEqual(len(s.starts), 1)
        res = s.call(s.stop)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
