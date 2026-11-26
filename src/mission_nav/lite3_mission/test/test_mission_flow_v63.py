"""
Mission control: stairs, final cell and manual hand-over (booklet v6.3).

Mission control alone with stand-ins for exploration, Nav2 (NavigateToPose
and Spin), the stairs behaviour and TF. The robot stands at the map origin
facing +x.

Scenario 1: exploration answers a cell goal, then a stairs goal with the
crossing direction +y, then the final cell. Expected: Nav2 to the line-up
point, then the CrossStairs action with that pose and direction (the
behaviour does the turning; ON_STAIRS while it runs, lock off), back to
EXPLORING, then
FINISHING, and on arrival the lock set with the state still FINISHING:
LAUNCH_ALIGN waits for the launch_align service (owner, 2026-11-26).
Scenario 2: the manual service during a goal gives MANUAL with the lock
set and the goal cancelled; start resumes exploring without a second
mission start message.
Scenario 3: a crossing that fails after the gait switch ends in PAUSED.
Scenario 4: a crossing refused before the gait switch (a wall, not a step)
ends in PAUSED too, with no further goal asked for; when the run is started
again the refusal is reported as failed with the next request. (Changed
2026-11-25 with the owner's approval: until then the robot explored on and
exploration could send it to another side of the stairs.)
Scenario 5: the same refusal for want of a scan ends in PAUSED: no other
side of the stairs would do better.
Scenario 6: in the final cell exploration says which way the opening is;
the robot turns to face it (Nav2 Spin) and only then sets the lock. It
stays FINISHING until launch_align, which enters LAUNCH_ALIGN and releases
the lock.
Scenario 9b: the finish service during a goal: the goal cancelled with no
outcome reported, FINISHING with the lock set and no LAUNCH_ALIGN by
itself; finish again is accepted as already finished; launch_align then
enters LAUNCH_ALIGN; start is refused there.
Scenario 9c: launch_align from PAUSED and from MANUAL; refused while
exploring; finish refused during a stairs crossing.
"""

import math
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
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_interfaces.action import CrossStairs
from lite3_mission_nav_interfaces.srv import NextGoal
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ManageLifecycleNodes
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Header
from std_srvs.srv import Trigger

S = MissionState
R = NextGoal.Response
LINEUP = (4.08, -0.14)
HEADING = math.pi / 2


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
                         # These scenarios test the manual path (the
                         # launch_align service after an arrival), which
                         # stays; by itself on arrival is the default since
                         # 2026-11-27 and is seen in the simulations.
                         'launch_align_on_arrival': False}],
            output='screen'),
        *[launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'tf_{child}',
            arguments=['--frame-id', parent, '--child-frame-id', child])
          for parent, child in tf],
        launch_testing.actions.ReadyToTest(),
    ])


class Stubs:
    """Exploration, Nav2 and the stairs behaviour in one node."""

    def __init__(self) -> None:
        self.node = rclpy.create_node('flow_v63_stubs')
        cb = ReentrantCallbackGroup()
        n = self.node
        self.states, self.locks, self.starts = [], [], []
        self.script = []                # NextGoal kinds still to answer
        self.outcomes = []              # last_outcome of each request
        self.nav_goals, self.spins, self.crossings = [], [], []
        self.nav_cancels = 0
        self.hold_nav = threading.Event()       # set: Nav2 goals stay open
        self.cross_ok = True
        self.idle_kind = R.KIND_WAIT    # answered when the script is empty
        self.none_heading = float('nan')
        self.cross_engaged = True
        self.cross_error = 'pitch 46 deg'
        self.lineup = LINEUP            # where the stairs goal is given
        self.nav_fail = False           # Nav2 aborts its goals
        self.in_crossing = threading.Event()
        self.finish_crossing = threading.Event()
        state_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(MissionState, '/mission/state',
                              lambda m: self.states.append(m.state),
                              state_qos, callback_group=cb)
        n.create_subscription(Bool, '/mission_nav/pause',
                              lambda m: self.locks.append(m.data), 10,
                              callback_group=cb)
        n.create_subscription(Header, '/mission/start', self.starts.append,
                              contract_qos.LATCHED, callback_group=cb)
        n.create_service(NextGoal, '/mission_nav/next_goal', self._next,
                         callback_group=cb)
        n.create_service(ManageLifecycleNodes,
                         '/lifecycle_manager_navigation/manage_nodes',
                         lambda q, r: setattr(r, 'success', True) or r,
                         callback_group=cb)
        accept = {'cancel_callback': lambda _: CancelResponse.ACCEPT,
                  'callback_group': cb}
        ActionServer(n, NavigateToPose, '/navigate_to_pose', self._nav,
                     **accept)
        ActionServer(n, Spin, '/spin', self._spin, **accept)
        ActionServer(n, CrossStairs, '/mission_nav/cross_stairs',
                     self._cross, **accept)
        self.start = n.create_client(Trigger, '/mission_nav/start',
                                     callback_group=cb)
        self.stop = n.create_client(Trigger, '/mission_nav/stop',
                                    callback_group=cb)
        self.manual = n.create_client(Trigger, '/mission_nav/manual',
                                      callback_group=cb)
        self.finish = n.create_client(Trigger, '/mission_nav/finish',
                                      callback_group=cb)
        self.launch_align = n.create_client(
            Trigger, '/mission_nav/launch_align', callback_group=cb)
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.hold_nav.clear()
        self.finish_crossing.set()
        self.executor.shutdown()
        self.node.destroy_node()

    def _next(self, req, res):
        self.outcomes.append(req.last_outcome)
        res.kind = self.script.pop(0) if self.script else self.idle_kind
        if res.kind == R.KIND_NONE:
            res.heading = self.none_heading
        res.goal.header.frame_id = 'map'
        res.goal.pose.orientation.w = 1.0
        if res.kind == R.KIND_STAIRS:
            res.goal.pose.position.x, res.goal.pose.position.y = self.lineup
            res.cell_x, res.cell_y, res.heading = 4, 1, HEADING
        elif res.kind == R.KIND_FINAL:
            res.goal.pose.position.x, res.goal.pose.position.y = 5.1, 2.04
            res.cell_x, res.cell_y = 5, 2
        else:
            res.goal.pose.position.x = 0.5
        return res

    def _nav(self, handle):
        p = handle.request.pose.pose.position
        self.nav_goals.append((p.x, p.y))
        while self.hold_nav.is_set():
            if handle.is_cancel_requested:
                self.nav_cancels += 1
                handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.05)
        if self.nav_fail:
            handle.abort()
            return NavigateToPose.Result()
        handle.succeed()
        return NavigateToPose.Result()

    def _spin(self, handle):
        self.spins.append(handle.request.target_yaw)
        handle.succeed()
        return Spin.Result()

    def _cross(self, handle):
        g = handle.request
        self.crossings.append((g.lineup_pose.pose.position.x,
                               g.lineup_pose.pose.position.y,
                               g.crossing_heading))
        self.in_crossing.set()
        self.finish_crossing.wait(10.0)
        self.finish_crossing.clear()
        self.in_crossing.clear()
        if self.cross_ok:
            handle.succeed()
            return CrossStairs.Result(success=True)
        handle.abort()
        return CrossStairs.Result(success=False, error=self.cross_error,
                                  engaged=self.cross_engaged)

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

    def wait(self, pred, timeout=10.0) -> bool:
        """Wait until pred() is true."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.05)
        return False


class TestFlow(unittest.TestCase):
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

    def test_1_stairs_then_final_cell(self):
        """Line up, turn, cross, carry on, finish and lock."""
        s = self.s
        self.assertTrue(s.wait(lambda: S.STATE_PAUSED in s.states))
        s.script = [R.KIND_CELL, R.KIND_STAIRS, R.KIND_FINAL]
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(s.in_crossing.is_set), 'no crossing')
        # Line-up goal, then the crossing; no Nav2 Spin.
        self.assertEqual(s.nav_goals[-1], pytest.approx(LINEUP))
        self.assertEqual(s.spins, [])
        self.assertEqual(s.crossings[0], pytest.approx((*LINEUP, HEADING)))
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_ON_STAIRS))
        time.sleep(1.5)
        self.assertFalse(s.locks[-1], 'lock set during the crossing')
        k = len(s.locks)
        s.finish_crossing.set()
        self.assertTrue(s.wait(lambda: S.STATE_FINISHING in s.states))
        self.assertTrue(s.wait(lambda: True in s.locks[k:]),
                        'lock not set in the final cell')
        time.sleep(1.0)
        self.assertTrue(s.locks[-1], 'lock released in the final cell')
        self.assertEqual(s.nav_goals[-1], pytest.approx((5.1, 2.04)))
        self.assertEqual(s.states, [S.STATE_PAUSED, S.STATE_EXPLORING,
                                    S.STATE_ON_STAIRS, S.STATE_EXPLORING,
                                    S.STATE_FINISHING])
        # The crossing was reported to exploration as reached.
        self.assertEqual(s.outcomes[:3], [NextGoal.Request.OUTCOME_NONE,
                                          NextGoal.Request.OUTCOME_REACHED,
                                          NextGoal.Request.OUTCOME_REACHED])
        self.assertEqual(len(s.starts), 1)
        # Exploration is told the final cell was reached.
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 4))
        self.assertEqual(s.outcomes[3], NextGoal.Request.OUTCOME_REACHED)
        # No further goal after the final cell.
        n = len(s.nav_goals)
        time.sleep(1.0)
        self.assertEqual(len(s.nav_goals), n)

    def test_2_manual_and_resume(self):
        """Manual: lock, goal cancelled; start resumes; one start message."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.hold_nav.set()
        s.script = [R.KIND_CELL, R.KIND_CELL]
        self.assertTrue(s.begin(), 'start refused')
        n = len(s.nav_goals)
        self.assertTrue(s.wait(lambda: len(s.nav_goals) > n and
                               s.states[-1] == S.STATE_EXPLORING))
        res = s.call(s.manual)
        self.assertTrue(res is not None and res.success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_MANUAL))
        self.assertTrue(s.wait(lambda: s.locks[-1]))
        s.hold_nav.clear()              # the cancelled goal ends
        time.sleep(1.0)
        goals_in_manual = len(s.nav_goals)
        time.sleep(1.0)
        self.assertEqual(len(s.nav_goals), goals_in_manual,
                         'a goal was sent in MANUAL')
        self.assertGreaterEqual(goals_in_manual, n)
        self.assertTrue(s.begin(), 'start from MANUAL refused')
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))
        self.assertTrue(s.wait(lambda: len(s.nav_goals) > goals_in_manual))
        self.assertTrue(s.wait(lambda: not s.locks[-1]))
        self.assertEqual(len(s.starts), 1, 'mission start announced twice')

    def test_3_failed_crossing_pauses(self):
        """A crossing that aborts on the steps: PAUSED, lock set."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.cross_ok = False
        s.outcomes.clear()
        s.script = [R.KIND_STAIRS, R.KIND_CELL]
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(s.in_crossing.is_set), 'no crossing')
        s.finish_crossing.set()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        self.assertTrue(s.wait(lambda: s.locks[-1]))
        time.sleep(1.0)
        self.assertEqual(s.states[-1], S.STATE_PAUSED)
        self.assertEqual(len(s.outcomes), 1, 'asked for a goal after a fault')

    def test_4_refused_crossing_pauses(self):
        """Refused before the gait switch: PAUSED; reported at the restart."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.cross_ok, s.cross_engaged = False, False
        s.cross_error = 'wall ahead, not a step'
        s.outcomes.clear()
        s.hold_nav.clear()
        s.script = [R.KIND_STAIRS, R.KIND_CELL]
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(s.in_crossing.is_set), 'no crossing')
        n = len(s.crossings)
        s.finish_crossing.set()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        self.assertTrue(s.wait(lambda: s.locks[-1]))
        time.sleep(1.0)
        self.assertEqual(s.states[-1], S.STATE_PAUSED)
        self.assertEqual(len(s.outcomes), 1, 'asked for a goal after a refusal')
        self.assertEqual(len(s.crossings), n, 'another crossing was started')
        # Started again by the operator: the refusal reaches exploration.
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2))
        self.assertEqual(s.outcomes[1], NextGoal.Request.OUTCOME_FAILED)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))

    def test_5_no_scan_pauses(self):
        """Refused for want of a scan: PAUSED, no other side tried."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.cross_ok, s.cross_engaged = False, False
        s.cross_error = 'no scan to confirm the step'
        s.outcomes.clear()
        s.script = [R.KIND_STAIRS, R.KIND_STAIRS]
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(s.in_crossing.is_set), 'no crossing')
        n = len(s.crossings)
        s.finish_crossing.set()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        time.sleep(1.0)
        self.assertEqual(len(s.crossings), n, 'another side was tried')
        self.assertTrue(s.locks[-1])

    def test_6_faces_the_opening_in_the_final_cell(self):
        """Arrived: turn to the heading exploration gives, then lock."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.cross_ok, s.cross_engaged = True, True
        s.hold_nav.clear()
        s.outcomes.clear()
        s.spins.clear()
        s.idle_kind, s.none_heading = R.KIND_NONE, math.pi / 2
        s.script = [R.KIND_FINAL]
        k = len(s.locks)
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(lambda: len(s.spins) >= 1),
                        'no turn to face the opening')
        self.assertEqual(s.spins[0], pytest.approx(math.pi / 2, abs=0.01))
        self.assertTrue(s.wait(lambda: True in s.locks[k:]), 'lock not set')
        time.sleep(1.0)
        self.assertEqual(s.states[-1], S.STATE_FINISHING,
                         'LAUNCH_ALIGN without the launch_align service')
        self.assertTrue(s.locks[-1])
        res = s.call(s.launch_align)
        self.assertTrue(res is not None and res.success, res)
        self.assertTrue(s.wait(
            lambda: s.states[-1] == S.STATE_LAUNCH_ALIGN))
        self.assertTrue(s.wait(lambda: not s.locks[-1]),
                        'lock kept in LAUNCH_ALIGN')
        self.assertEqual(s.outcomes[:2], [NextGoal.Request.OUTCOME_NONE,
                                          NextGoal.Request.OUTCOME_REACHED])
        s.idle_kind = R.KIND_WAIT

    def test_7_goes_on_to_the_middle_of_the_final_cell(self):
        """A second final goal after the first: driven to, then the turn."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.outcomes.clear()
        s.spins.clear()
        s.idle_kind, s.none_heading = R.KIND_NONE, math.pi / 2
        s.script = [R.KIND_FINAL, R.KIND_FINAL]
        goals, states = len(s.nav_goals), len(s.states)
        k = len(s.locks)
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(lambda: len(s.spins) >= 1),
                        'no turn to face the opening')
        self.assertEqual(len(s.nav_goals), goals + 2)
        self.assertTrue(s.wait(lambda: True in s.locks[k:]), 'lock not set')
        self.assertEqual(s.outcomes[:3], [NextGoal.Request.OUTCOME_NONE,
                                          NextGoal.Request.OUTCOME_REACHED,
                                          NextGoal.Request.OUTCOME_REACHED])
        # FINISHING throughout: the first arrival is not the end.
        self.assertEqual(s.states[states:],
                         [S.STATE_EXPLORING, S.STATE_FINISHING])
        s.idle_kind = R.KIND_WAIT

    def test_8_no_nav2_approach_at_the_lineup_point(self):
        """A stairs goal 0.2 m from the robot: the crossing starts at once."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.cross_ok, s.lineup = True, (0.2, 0.0)
        s.script = [R.KIND_STAIRS, R.KIND_CELL]
        goals, n = len(s.nav_goals), len(s.crossings)
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(s.in_crossing.is_set), 'no crossing')
        self.assertEqual(len(s.nav_goals), goals, 'a Nav2 goal was sent')
        self.assertEqual(s.crossings[n], pytest.approx((0.2, 0.0, HEADING)))
        self.assertEqual(s.states[-1], S.STATE_ON_STAIRS)
        s.finish_crossing.set()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_EXPLORING))

    def test_9_failed_approach_far_from_the_lineup_point_fails(self):
        """Nav2 gives up 4 m from the line-up point: no crossing, failed."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.cross_ok, s.lineup, s.nav_fail = True, LINEUP, True
        s.outcomes.clear()
        s.script = [R.KIND_STAIRS]
        s.idle_kind = R.KIND_WAIT
        n = len(s.crossings)
        self.assertTrue(s.begin(), 'start refused')
        # 4 m from the line-up point: a failed approach stays a failure.
        self.assertTrue(s.wait(lambda: len(s.outcomes) >= 2))
        self.assertEqual(s.outcomes[1], NextGoal.Request.OUTCOME_FAILED)
        self.assertEqual(len(s.crossings), n, 'crossed after a far failure')
        s.nav_fail = False

    def test_9b_operator_finish_during_a_goal(self):
        """Finish: goal cancelled, no outcome, lock set; then launch_align."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        s.hold_nav.set()
        s.idle_kind = R.KIND_WAIT
        s.script = [R.KIND_CELL]
        n, cancels = len(s.nav_goals), s.nav_cancels
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(lambda: len(s.nav_goals) > n and
                               s.states[-1] == S.STATE_EXPLORING))
        asked = len(s.outcomes)
        res = s.call(s.finish)
        self.assertTrue(res is not None and res.success, res)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_FINISHING))
        self.assertTrue(s.wait(lambda: s.locks[-1]), 'lock not set')
        self.assertTrue(s.wait(lambda: s.nav_cancels > cancels),
                        'goal not cancelled')
        s.hold_nav.clear()
        time.sleep(1.5)
        self.assertEqual(len(s.outcomes), asked, 'exploration asked again')
        self.assertEqual(s.states[-1], S.STATE_FINISHING,
                         'LAUNCH_ALIGN without the launch_align service')
        res = s.call(s.finish)
        self.assertTrue(res.success and 'already' in res.message, res)
        res = s.call(s.launch_align)
        self.assertTrue(res.success, res)
        self.assertTrue(s.wait(
            lambda: s.states[-1] == S.STATE_LAUNCH_ALIGN))
        self.assertTrue(s.wait(lambda: not s.locks[-1]))
        self.assertFalse(s.call(s.start).success)
        self.assertFalse(s.call(s.finish).success)

    def test_9c_launch_align_entries_and_refusals(self):
        """launch_align from PAUSED and MANUAL only; no finish mid-crossing."""
        s = self.s
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        self.assertTrue(s.call(s.launch_align).success)
        self.assertTrue(s.wait(
            lambda: s.states[-1] == S.STATE_LAUNCH_ALIGN))
        self.assertTrue(s.call(s.manual).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_MANUAL))
        self.assertTrue(s.call(s.launch_align).success)
        self.assertTrue(s.wait(
            lambda: s.states[-1] == S.STATE_LAUNCH_ALIGN))
        self.assertTrue(s.call(s.stop).success)
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        # Exploring: refused, nothing changes.
        s.hold_nav.set()
        s.script = [R.KIND_CELL]
        n = len(s.nav_goals)
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(lambda: len(s.nav_goals) > n and
                               s.states[-1] == S.STATE_EXPLORING))
        res = s.call(s.launch_align)
        self.assertFalse(res.success, res)
        self.assertEqual(s.states[-1], S.STATE_EXPLORING)
        self.assertTrue(s.call(s.stop).success)
        s.hold_nav.clear()
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_PAUSED))
        # On the stairs: finish refused, the crossing goes on.
        s.cross_ok, s.lineup = True, LINEUP
        s.script = [R.KIND_STAIRS]
        self.assertTrue(s.begin(), 'start refused')
        self.assertTrue(s.wait(s.in_crossing.is_set), 'no crossing')
        self.assertTrue(s.wait(lambda: s.states[-1] == S.STATE_ON_STAIRS))
        res = s.call(s.finish)
        self.assertFalse(res.success, res)
        self.assertEqual(s.states[-1], S.STATE_ON_STAIRS)
        s.finish_crossing.set()
        self.assertTrue(s.wait(lambda: s.states[-1] != S.STATE_ON_STAIRS))
        self.assertTrue(s.call(s.stop).success)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
