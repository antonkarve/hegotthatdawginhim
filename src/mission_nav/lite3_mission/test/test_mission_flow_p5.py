"""
Mission control: terrain, curtain, covered lidar, the gait at the start.

PLAN_P5_MISSION_NAV.md task 5. Mission control alone with stand-ins for
exploration, Nav2, the terrain, curtain and lidar behaviours, set_gait and
TF (map = arena; the robot at the origin).

1. The ordinary gait is requested at the start and the first goal waits
   for it. A terrain goal: Nav2 to the line-up point, then CrossTerrain
   with the route, ON_TERRAIN while it runs, reported as reached.
2. A terrain crossing that fails in the terrain gait ends PAUSED; one
   refused before the gait switch is reported failed and exploring goes on.
3. A curtain goal with a fresh hint for that side: PushCurtain with the
   line-up pose and the distance, PUSHING_CURTAIN while it runs.
4. A curtain goal without a fresh hint: no push, reported failed.
5. The lidar reported covered during a Nav2 goal: the goal is cancelled,
   ClearLidar runs, the state stays EXPLORING and exploring goes on. A
   lidar that is not cleared ends PAUSED.
6. The lidar covered by the curtain just passed: it is cleared, and the
   push is still reported to exploration as reached (found in simulation
   2026-11-25: the result was dropped and the curtain pushed 11 times).
7. A terrain route that starts where the robot stands (it is inside the
   terrain cell behind a curtain): no Nav2 goal, the crossing starts at
   once.
8. Stop during a crossing (the operator after a remote stand/sit,
   overnight plan L3): PAUSED with the lock set, the crossing abandoned and
   its late result ignored; the next start explores on with the ordinary
   gait requested again and nothing reported for the abandoned crossing.
9. Exploration ended short (cells seen but not reached): the next start
   asks exploration to retry the cells written off (OUTCOME_RETRY), once;
   a start after a complete exploration does not (owner, 2026-11-26).
9b. Manual takeover during a goal (rr manual-mode, overnight plan L3):
    MANUAL with the lock set and the goal cancelled; the next start explores
    on with the gait requested again and no outcome for the cancelled goal,
    so exploration does not count it against the cell.
"""

import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import Hint, MissionState
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_interfaces.action import (
    ClearLidar, CrossTerrain, PushCurtain)
from lite3_mission_nav_interfaces.srv import NextGoal, SetGait
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

S = MissionState
R = NextGoal.Response
Q = NextGoal.Request
TERRAIN_ROUTE = [(0.0, 0.0), (2.04, 0.0)]       # from where the robot stands
FAR_ROUTE = [(1.02, 1.02), (1.02, 3.06)]        # needs a Nav2 approach first
CURTAIN_ROUTE = [(1.02, 0.0), (2.04, 0.0)]      # between (1, 0) and (2, 0)
SETTLE_S = 1.0
RETRY_WAIT_S = 1.0              # auto_retry_wait_s in this test (5 s on the robot)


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
                        {'arena_yaml_path': arena_yaml,
                         'start_gait_settle_s': SETTLE_S,
                         'curtain_wait_s': 2.0,
                         # Scenarios 3 and 4 test the fresh-hint rule of
                         # docs/SPEC.md 7.3, off by default since 2026-11-27.
                         'curtain_fresh_hint_required': True,
                         'auto_retry_wait_s': RETRY_WAIT_S}],
            output='screen'),
        *[launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'tf_{child}',
            arguments=['--frame-id', parent, '--child-frame-id', child])
          for parent, child in tf],
        launch_testing.actions.ReadyToTest(),
    ])


def _pose(x, y):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.w = 1.0
    return p


class Stubs:
    """Exploration, Nav2 and the P5 behaviours in one node."""

    def __init__(self) -> None:
        n = self.node = rclpy.create_node('flow_p5_stubs')
        cb = ReentrantCallbackGroup()
        self.states, self.locks = [], []
        self.script, self.outcomes = [], []
        self.unreached = []             # KIND_NONE: cells seen, not reached
        self.nav_goals, self.nav_times, self.nav_cancelled = [], [], 0
        self.gaits, self.gait_times = [], []
        self.terrain_goals, self.curtain_goals, self.lidar_goals = [], [], 0
        self.hold_nav = threading.Event()
        self.in_behaviour = threading.Event()
        self.finish = threading.Event()
        self.ok, self.engaged, self.error = True, True, 'pitch'
        self.hint_stamp_offset_s = None     # None: no curtain hint is sent
        self.terrain_route = TERRAIN_ROUTE
        state_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(MissionState, '/mission/state',
                              lambda m: self.states.append(m.state),
                              state_qos, callback_group=cb)
        n.create_subscription(Bool, '/mission_nav/pause',
                              lambda m: self.locks.append(m.data), 10,
                              callback_group=cb)
        n.create_service(NextGoal, '/mission_nav/next_goal', self._next,
                         callback_group=cb)
        n.create_service(SetGait, '/mission_nav/set_gait', self._gait,
                         callback_group=cb)
        n.create_service(ManageLifecycleNodes,
                         '/lifecycle_manager_navigation/manage_nodes',
                         lambda q, r: setattr(r, 'success', True) or r,
                         callback_group=cb)
        accept = {'cancel_callback': lambda _: CancelResponse.ACCEPT,
                  'callback_group': cb}
        ActionServer(n, NavigateToPose, '/navigate_to_pose', self._nav,
                     **accept)
        ActionServer(n, CrossTerrain, '/mission_nav/cross_terrain',
                     self._terrain, **accept)
        ActionServer(n, PushCurtain, '/mission_nav/push_curtain',
                     self._curtain, **accept)
        ActionServer(n, ClearLidar, '/mission_nav/clear_lidar', self._lidar,
                     **accept)
        self.hints = n.create_publisher(Hint, '/perception/hints',
                                        contract_qos.HINTS)
        self.covered = n.create_publisher(
            Bool, '/mission_nav/lidar_covered', contract_qos.LATCHED)
        n.create_timer(0.2, self._send_hint, callback_group=cb)
        self.start = n.create_client(Trigger, '/mission_nav/start',
                                     callback_group=cb)
        self.stop = n.create_client(Trigger, '/mission_nav/stop',
                                    callback_group=cb)
        self.manual = n.create_client(Trigger, '/mission_nav/manual',
                                      callback_group=cb)
        self.executor = MultiThreadedExecutor(num_threads=8)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.hold_nav.clear()
        self.finish.set()
        self.executor.shutdown()
        self.node.destroy_node()

    def _send_hint(self):
        if self.hint_stamp_offset_s is None:
            return
        h = Hint()
        h.header.frame_id = 'arena'
        t = self.node.get_clock().now().nanoseconds * 1e-9 \
            - self.hint_stamp_offset_s
        h.header.stamp.sec = int(t)
        h.header.stamp.nanosec = int((t - int(t)) * 1e9)
        h.hint_id, h.kind, h.confidence = 7, Hint.KIND_CURTAIN, 0.9
        h.near_cell_x, h.near_cell_y = 1, 0
        h.far_cell_x, h.far_cell_y = 2, 0
        self.hints.publish(h)

    def _gait(self, req, res):
        self.gaits.append(req.gait)
        self.gait_times.append(time.monotonic())
        res.success = True
        return res

    def _next(self, req, res):
        self.outcomes.append(req.last_outcome)
        res.kind = self.script.pop(0) if self.script else R.KIND_WAIT
        res.goal.header.frame_id = 'map'
        res.goal.pose.orientation.w = 1.0
        if res.kind == R.KIND_NONE:
            res.unreached_cells = list(self.unreached)
        if res.kind == R.KIND_TERRAIN:
            res.cell_x, res.cell_y = 1, 0
            res.route = [_pose(*p) for p in self.terrain_route]
            res.goal.pose.position.x = self.terrain_route[0][0]
            res.goal.pose.position.y = self.terrain_route[0][1]
        elif res.kind == R.KIND_CURTAIN:
            res.goal.pose.position.x = CURTAIN_ROUTE[0][0]
            res.cell_x, res.cell_y = 1, 0
            res.route = [_pose(*p) for p in CURTAIN_ROUTE]
        else:
            res.goal.pose.position.x = 0.5
        return res

    def _nav(self, handle):
        p = handle.request.pose.pose.position
        self.nav_goals.append((p.x, p.y))
        self.nav_times.append(time.monotonic())
        while self.hold_nav.is_set():
            if handle.is_cancel_requested:
                self.nav_cancelled += 1
                handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.05)
        handle.succeed()
        return NavigateToPose.Result()

    def _behaviour(self, handle, result):
        self.in_behaviour.set()
        self.finish.wait(10.0)
        self.finish.clear()
        self.in_behaviour.clear()
        if self.ok:
            handle.succeed()
            result.success = True
        else:
            handle.abort()
            result.success, result.error = False, self.error
        return result

    def _terrain(self, handle):
        self.terrain_goals.append([(p.pose.position.x, p.pose.position.y)
                                   for p in handle.request.route])
        result = self._behaviour(handle, CrossTerrain.Result())
        result.engaged = self.engaged
        return result

    def _curtain(self, handle):
        g = handle.request
        self.curtain_goals.append((g.start_pose.pose.position.x,
                                   g.start_pose.pose.position.y,
                                   g.push_distance_m))
        return self._behaviour(handle, PushCurtain.Result())

    def _lidar(self, handle):
        self.lidar_goals += 1
        return self._behaviour(handle, ClearLidar.Result())

    def call(self, client, timeout=5.0):
        """Call a Trigger service; return the response or None."""
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(Trigger.Request())
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.result()

    def begin(self):
        """Call start until accepted."""
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            res = self.call(self.start)
            if res is not None and res.success:
                return True
            time.sleep(1.0)
        return False

    def restart(self, script):
        """Stop, reset the record and start again with a script."""
        assert self.call(self.stop).success
        assert self.wait(lambda: self.states[-1] == S.STATE_PAUSED)
        self.hold_nav.clear()
        self.finish.clear()
        self.ok, self.engaged, self.error = True, True, 'pitch'
        self.outcomes.clear()
        self.script = list(script)
        return self.begin()

    def wait(self, pred, timeout=10.0) -> bool:
        """Wait until pred() is true."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.05)
        return False


class TestFlowP5(unittest.TestCase):
    """Scripted goals against mission control."""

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

    def test_1_start_gait_and_terrain(self):
        """Gait at the start, then line up, cross, carry on."""
        s = self.s
        self.assertTrue(s.wait(lambda: S.STATE_PAUSED in s.states))
        s.script = [R.KIND_CELL, R.KIND_TERRAIN, R.KIND_CELL]
        s.terrain_route = FAR_ROUTE
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(s.in_behaviour.is_set), 'no crossing')
        self.assertEqual(s.gaits, [SetGait.Request.GAIT_NORMAL])
        # The first goal waited for the gait to settle.
        self.assertGreaterEqual(s.nav_times[0] - s.gait_times[0],
                                SETTLE_S - 0.3)
        self.assertEqual(s.nav_goals[-1], pytest.approx(FAR_ROUTE[0]))
        self.assertEqual(s.terrain_goals,
                         [[pytest.approx(p) for p in FAR_ROUTE]])
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_ON_TERRAIN))
        time.sleep(1.2)
        self.assertFalse(s.locks[-1], 'lock set during the crossing')
        s.finish.set()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 3))
        self.assertEqual(s.outcomes[:3], [Q.OUTCOME_NONE, Q.OUTCOME_REACHED,
                                          Q.OUTCOME_REACHED])
        self.assertEqual(s.states, [S.STATE_PAUSED, S.STATE_EXPLORING,
                                    S.STATE_ON_TERRAIN, S.STATE_EXPLORING])

    def test_2_terrain_failures(self):
        """Failed in the terrain gait, or refused before it: carry on."""
        # Until 2026-11-26 a crossing that failed in the terrain gait
        # paused the run; the owner then had it carry on (run10: two pauses
        # that rr go resolved). terrain_fail_pauses true gives the pause.
        s = self.s
        self.assertTrue(s.restart([R.KIND_TERRAIN, R.KIND_CELL]))
        self.assertTrue(s.wait(s.in_behaviour.is_set), 'no crossing')
        s.ok = False
        s.finish.set()
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2))
        self.assertEqual(s.outcomes[1], Q.OUTCOME_FAILED)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        self.assertNotIn(S.STATE_PAUSED, s.states[-2:])
        self.assertFalse(s.locks[-1])

        self.assertTrue(s.restart([R.KIND_TERRAIN, R.KIND_CELL]))
        self.assertTrue(s.wait(s.in_behaviour.is_set), 'no crossing')
        s.ok, s.engaged = False, False
        s.finish.set()
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2))
        self.assertEqual(s.outcomes[1], Q.OUTCOME_FAILED)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        self.assertFalse(s.locks[-1])

    def test_3_curtain_with_a_fresh_hint(self):
        """Line up, fresh hint for the side, push, carry on."""
        s = self.s
        s.hint_stamp_offset_s = 0.0
        self.assertTrue(s.restart([R.KIND_CURTAIN, R.KIND_CELL]))
        self.assertTrue(s.wait(s.in_behaviour.is_set), 'no push')
        self.assertEqual(s.nav_goals[-1], pytest.approx(CURTAIN_ROUTE[0]))
        self.assertEqual(s.curtain_goals[-1],
                         pytest.approx((1.02, 0.0, 1.02)))
        self.assertTrue(s.wait(
            lambda: s.states[-1] == S.STATE_PUSHING_CURTAIN))
        s.finish.set()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2))
        self.assertEqual(s.outcomes[1], Q.OUTCOME_REACHED)

    def test_4_curtain_without_a_fresh_hint(self):
        """A hint 5 s old: no push, reported failed, exploring goes on."""
        s = self.s
        s.hint_stamp_offset_s = 5.0
        pushes = len(s.curtain_goals)
        self.assertTrue(s.restart([R.KIND_CURTAIN, R.KIND_CELL]))
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2, timeout=12.0))
        self.assertEqual(s.outcomes[1], Q.OUTCOME_FAILED)
        self.assertEqual(len(s.curtain_goals), pushes)
        self.assertNotIn(S.STATE_PUSHING_CURTAIN, s.states[-2:])
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        s.hint_stamp_offset_s = None

    def test_5_covered_lidar(self):
        """Goal dropped, lidar cleared, exploring goes on; else PAUSED."""
        s = self.s
        s.hold_nav.set()
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.finish.clear()
        s.ok = True
        s.outcomes.clear()
        s.script = [R.KIND_CELL, R.KIND_CELL, R.KIND_CELL]
        self.assertTrue(s.begin(), 'start refused')
        n = len(s.nav_goals)
        self.assertTrue(s.wait(lambda: len(s.nav_goals) > n))
        cancelled = s.nav_cancelled
        s.covered.publish(Bool(data=True))
        self.assertTrue(s.wait(s.in_behaviour.is_set), 'lidar not cleared')
        self.assertTrue(s.wait(lambda: s.nav_cancelled > cancelled))
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        goals = len(s.nav_goals)
        time.sleep(0.8)
        self.assertEqual(len(s.nav_goals), goals, 'a goal while covered')
        s.covered.publish(Bool(data=False))
        s.finish.set()
        self.assertTrue(s.wait(lambda: len(s.nav_goals) > goals))
        # The dropped goal was not reported as failed.
        self.assertEqual(s.outcomes[1], Q.OUTCOME_NONE)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)

        lidar = s.lidar_goals
        s.covered.publish(Bool(data=True))
        self.assertTrue(s.wait(lambda: s.lidar_goals > lidar))
        self.assertTrue(s.wait(s.in_behaviour.is_set))
        s.ok, s.error = False, 'lidar still covered'
        s.finish.set()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        self.assertTrue(s.wait(lambda: s.locks[-1]))
        s.covered.publish(Bool(data=False))

    def test_6_cover_after_the_curtain_keeps_the_outcome(self):
        """Covered at the end of the push: cleared, push reported reached."""
        s = self.s
        s.hint_stamp_offset_s = 0.0
        self.assertTrue(s.restart([R.KIND_CURTAIN, R.KIND_CELL]))
        self.assertTrue(s.wait(s.in_behaviour.is_set), 'no push')
        self.assertTrue(s.wait(
            lambda: s.states[-1] == S.STATE_PUSHING_CURTAIN))
        lidar = s.lidar_goals
        s.covered.publish(Bool(data=True))
        time.sleep(0.5)
        s.finish.set()                      # the push ends, lidar covered
        self.assertTrue(s.wait(lambda: s.lidar_goals > lidar),
                        'lidar not cleared after the push')
        self.assertTrue(s.wait(s.in_behaviour.is_set))
        self.assertEqual(len(s.outcomes), 1, 'a goal while covered')
        s.covered.publish(Bool(data=False))
        s.finish.set()
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2))
        self.assertEqual(s.outcomes[1], Q.OUTCOME_REACHED)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        s.hint_stamp_offset_s = None

    def test_7_leaving_a_terrain_cell_needs_no_approach(self):
        """Route from where the robot stands: crossing without a Nav2 goal."""
        s = self.s
        s.covered.publish(Bool(data=False))
        s.terrain_route = TERRAIN_ROUTE
        self.assertTrue(s.restart([R.KIND_TERRAIN, R.KIND_CELL]))
        goals, crossings = len(s.nav_goals), len(s.terrain_goals)
        self.assertTrue(s.wait(lambda: len(s.terrain_goals) > crossings),
                        'no crossing')
        self.assertTrue(s.wait(s.in_behaviour.is_set))
        self.assertEqual(len(s.nav_goals), goals, 'a Nav2 goal was sent')
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_ON_TERRAIN))
        s.finish.set()
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2))
        self.assertEqual(s.outcomes[1], Q.OUTCOME_REACHED)

    def test_8_stop_during_a_crossing_then_go(self):
        """Stop aborts the crossing; go explores on from where it stands."""
        s = self.s
        self.assertTrue(s.restart([R.KIND_TERRAIN, R.KIND_CELL]))
        self.assertTrue(s.wait(s.in_behaviour.is_set), 'no crossing')
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_ON_TERRAIN))
        gaits = len(s.gaits)
        res = s.call(s.stop)
        self.assertTrue(res is not None and res.success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        self.assertTrue(s.wait(lambda: s.locks[-1]))
        # The behaviour ends after the stop: its result must not count.
        s.finish.set()
        self.assertTrue(s.wait(lambda: not s.in_behaviour.is_set()))
        time.sleep(0.5)
        self.assertEqual(s.states[-1], S.STATE_PAUSED)
        asked = len(s.outcomes)
        s.script = [R.KIND_CELL]
        self.assertTrue(s.begin(), 'start refused after the stop')
        self.assertTrue(s.wait(lambda: len(s.outcomes) > asked))
        self.assertEqual(s.outcomes[asked], Q.OUTCOME_NONE)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        self.assertEqual(len(s.gaits), gaits + 1, 'gait not requested again')
        self.assertFalse(s.locks[-1])

    def test_9_go_after_ended_short_retries_once(self):
        """Ended short: three retries by itself, PAUSED; go retries once."""
        # 2026-11-26 (owner): the retry rr go gave in run10 and run11 now
        # comes by itself, auto_retry_max (3) times, before the pause.
        s = self.s
        s.unreached = [3, 1]
        self.assertTrue(s.restart([R.KIND_NONE] * 4))
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 4 and
                               s.states[-1] == S.STATE_PAUSED,
                               timeout=10.0 + 3 * RETRY_WAIT_S))
        self.assertEqual(s.outcomes[:4], [Q.OUTCOME_NONE] +
                         [Q.OUTCOME_RETRY] * 3)
        time.sleep(RETRY_WAIT_S + 1.0)
        self.assertEqual(len(s.outcomes), 4, 'a fourth retry by itself')
        s.unreached = []
        for expected in (Q.OUTCOME_RETRY, Q.OUTCOME_NONE):
            asked = len(s.outcomes)
            s.script = [R.KIND_NONE]
            self.assertTrue(s.begin(), 'start refused')
            self.assertTrue(s.wait(lambda: len(s.outcomes) > asked))
            self.assertEqual(s.outcomes[asked], expected)
            self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))

    def test_9b_manual_during_a_goal_then_go(self):
        """Manual cancels the goal; go explores on with nothing stale."""
        s = self.s
        goals = len(s.nav_goals)
        self.assertTrue(s.restart([R.KIND_CELL, R.KIND_CELL]))
        s.hold_nav.set()
        self.assertTrue(s.wait(lambda: len(s.nav_goals) > goals))
        cancelled = s.nav_cancelled
        gaits = len(s.gaits)
        res = s.call(s.manual)
        self.assertTrue(res is not None and res.success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_MANUAL))
        self.assertTrue(s.wait(lambda: s.locks[-1]))
        self.assertTrue(s.wait(lambda: s.nav_cancelled > cancelled))
        s.hold_nav.clear()
        asked = len(s.outcomes)
        s.script = [R.KIND_CELL]
        self.assertTrue(s.begin(), 'start refused after manual')
        self.assertTrue(s.wait(lambda: len(s.outcomes) > asked))
        self.assertEqual(s.outcomes[asked], Q.OUTCOME_NONE)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        self.assertEqual(len(s.gaits), gaits + 1, 'gait not requested again')
        self.assertFalse(s.locks[-1])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
