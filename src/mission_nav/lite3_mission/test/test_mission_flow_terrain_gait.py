"""
Mission control: the gait with terrain cells driven through.

Owner, 2026-11-26: a terrain cell is a goal and a path like any other cell;
the terrain gait is switched on in the cell before and off only when the
robot is off the tile (tilted up, down and level again) and in a cell
without props. Mission control alone with stand-ins for exploration, Nav2,
set_gait, the IMU, the map and TF (map = arena). Terrain cell (2, 0); the
robot starts in the middle of (1, 0).

1. The ordinary gait at the start. A goal in the centre of the terrain cell:
   the terrain gait is requested before the goal is sent to Nav2.
2. In the terrain cell, with a goal in the cell after: no gait request. The
   robot climbs (tilt), walks on top and into the cell after without
   coming down: the terrain gait stays.
3. It comes down and walks level, in a cell with a prop: the gait stays.
4. The prop gone from the map: the Nav2 goal is cancelled, the ordinary gait
   requested, and the same goal sent again.
5. Detours (owner, 2026-11-27; run69): an attention request is declined
   while the robot is on the terrain cell, and one for a cell already
   explored is declined anywhere; one for a cell not explored, off the
   terrain, is accepted.
"""

import math
import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import AttentionRequest, MissionState
from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_interfaces.srv import NextGoal, SetGait
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32MultiArray
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

S = MissionState
R = NextGoal.Response
G = SetGait.Request
PITCH = 1.02
SETTLE_S = 0.5
MAP_RES, MAP_SIZE, MAP_ORIGIN = 0.05, 120, -1.0


def _share(*p):
    return os.path.join(get_package_share_directory('lite3_mission'), *p)


@pytest.mark.rostest
def generate_test_description():
    """Launch mission control and the static map -> arena transform."""
    arena_yaml = os.path.join(get_package_share_directory('lite3_bringup'),
                              'config', 'arena.yaml')
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='lite3_mission', executable='mission_control_node',
            parameters=[_share('config', 'mission_nav.yaml'),
                        {'arena_yaml_path': arena_yaml,
                         'terrain_drive_through': True,
                         'start_gait_settle_s': SETTLE_S,
                         'gait_stop_hold_s': SETTLE_S,
                         'gait_settle_s': SETTLE_S,
                         # The stand-in tile is 1.5 m long (step 2 needs
                         # the robot up and clear of the cell reported).
                         'terrain_flat_reset_m': 2.0}],
            output='screen'),
        launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--frame-id', 'map', '--child-frame-id', 'arena']),
        launch_testing.actions.ReadyToTest(),
    ])


class Stubs:
    """Exploration, Nav2, set_gait, the IMU, the map and the robot's pose."""

    def __init__(self) -> None:
        n = self.node = rclpy.create_node('flow_terrain_gait_stubs')
        cb = ReentrantCallbackGroup()
        self.states = []
        self.goals = []                 # (x, y) exploration answers with
        self.nav_goals, self.nav_times, self.nav_cancelled = [], [], 0
        self.gaits, self.gait_times = [], []
        self.reach = threading.Event()      # set: the goal now driven succeeds
        self.x, self.pitch = PITCH, 0.0
        self.closing = False
        n.create_subscription(MissionState, '/mission/state',
                              lambda m: self.states.append(m.state),
                              contract_qos.MISSION_STATE, callback_group=cb)
        n.create_service(NextGoal, '/mission_nav/next_goal', self._next,
                         callback_group=cb)
        n.create_service(SetGait, '/mission_nav/set_gait', self._gait,
                         callback_group=cb)
        n.create_service(ManageLifecycleNodes,
                         '/lifecycle_manager_navigation/manage_nodes',
                         lambda q, r: setattr(r, 'success', True) or r,
                         callback_group=cb)
        ActionServer(n, NavigateToPose, '/navigate_to_pose', self._nav,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self._tf = n.create_publisher(TFMessage, '/tf', 10)
        self._imu = n.create_publisher(Imu, '/imu/data',
                                       qos_profile_sensor_data)
        self._map = n.create_publisher(OccupancyGrid, '/map',
                                       contract_qos.LATCHED)
        self._terrain = n.create_publisher(
            Int32MultiArray, '/mission_nav/terrain_cells',
            contract_qos.LATCHED)
        self._terrain.publish(Int32MultiArray(data=[2, 0]))
        self._attention = n.create_publisher(
            AttentionRequest, '/perception/attention', contract_qos.ATTENTION)
        n.create_timer(0.02, self._tick, callback_group=cb)
        self.start = n.create_client(Trigger, '/mission_nav/start',
                                     callback_group=cb)
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.closing = True
        self.executor.shutdown()
        self.node.destroy_node()

    def _tick(self):
        stamp = self.node.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id = stamp, 'map'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = float(self.x)
        t.transform.rotation.w = 1.0
        self._tf.publish(TFMessage(transforms=[t]))
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'base_link'
        imu.orientation.y = math.sin(self.pitch / 2.0)
        imu.orientation.w = math.cos(self.pitch / 2.0)
        self._imu.publish(imu)

    def publish_map(self, prop_in_3_0: bool) -> None:
        """Publish free floor, with or without a box in the middle of (3, 0)."""
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.info.resolution = MAP_RES
        m.info.width = m.info.height = MAP_SIZE
        m.info.origin.position.x = m.info.origin.position.y = MAP_ORIGIN
        m.info.origin.orientation.w = 1.0
        data = [0] * (MAP_SIZE * MAP_SIZE)
        if prop_in_3_0:
            for row in range(18, 22):           # y -0.10 .. 0.10
                for col in range(80, 84):       # x 3.00 .. 3.20
                    data[row * MAP_SIZE + col] = 100
        m.data = data
        self._map.publish(m)

    def ask_detour(self, request_id: int, cell) -> None:
        """Publish a second-view request for a cell, good for 30 s."""
        m = AttentionRequest()
        m.header.frame_id = 'arena'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.request_id, m.type = request_id, AttentionRequest.TYPE_SECOND_VIEW
        m.has_target, m.priority = True, 1
        m.cell_x, m.cell_y = cell
        t = self.node.get_clock().now().nanoseconds * 1e-9 + 30.0
        m.expires.sec, m.expires.nanosec = int(t), int((t - int(t)) * 1e9)
        m.reason = 'test'
        self._attention.publish(m)

    def walk_to(self, x: float, speed: float = 0.4) -> None:
        """Move the robot along x in small steps."""
        step = math.copysign(speed * 0.02, x - self.x)
        while abs(x - self.x) > abs(step):
            self.x += step
            time.sleep(0.02)
        self.x = x

    def _gait(self, req, res):
        self.gaits.append(req.gait)
        self.gait_times.append(time.monotonic())
        res.success = True
        return res

    def _next(self, req, res):
        res.goal.header.frame_id = 'map'
        res.goal.pose.orientation.w = 1.0
        if not self.goals:
            res.kind = R.KIND_WAIT
            return res
        res.kind = R.KIND_CELL
        res.goal.pose.position.x, res.goal.pose.position.y = self.goals.pop(0)
        return res

    def _nav(self, handle):
        p = handle.request.pose.pose.position
        self.nav_goals.append((p.x, p.y))
        self.nav_times.append(time.monotonic())
        while not self.reach.is_set() and not self.closing:
            if handle.is_cancel_requested:
                self.nav_cancelled += 1
                handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.05)
        self.reach.clear()
        handle.succeed()
        return NavigateToPose.Result()

    def begin(self) -> bool:
        """Call start until accepted."""
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            if self.start.wait_for_service(timeout_sec=2.0):
                fut = self.start.call_async(Trigger.Request())
                stop = time.monotonic() + 5.0
                while not fut.done() and time.monotonic() < stop:
                    time.sleep(0.05)
                if fut.result() is not None and fut.result().success:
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


class TestTerrainGait(unittest.TestCase):
    """One drive into, over and out of a terrain cell."""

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

    def test_gait_through_a_terrain_cell(self):
        """Terrain gait before the cell; ordinary gait only off it."""
        s = self.s
        s.publish_map(prop_in_3_0=True)
        s.goals = [(2 * PITCH, 0.0), (3 * PITCH, 0.0)]
        self.assertTrue(s.begin(), 'start refused')

        # 1. Ordinary gait at the start, terrain gait before the first goal.
        self.assertTrue(s.wait(lambda: len(s.nav_goals) == 1), 'no goal')
        self.assertEqual(s.gaits, [G.GAIT_NORMAL, G.GAIT_TERRAIN])
        self.assertEqual(s.nav_goals[0], pytest.approx((2 * PITCH, 0.0)))
        self.assertGreaterEqual(s.nav_times[0] - s.gait_times[1],
                                SETTLE_S - 0.2)
        self.assertEqual(s.nav_cancelled, 0)

        # 2. Up onto the tile and to its centre: the goal is reached.
        s.walk_to(1.5)
        s.pitch = -0.45
        s.walk_to(1.7)
        s.pitch = 0.07
        s.walk_to(2 * PITCH)
        s.reach.set()
        self.assertTrue(s.wait(lambda: len(s.nav_goals) == 2), 'no 2nd goal')
        self.assertEqual(s.nav_goals[1], pytest.approx((3 * PITCH, 0.0)))
        # 5a. On the terrain cell: no detour, not even to a new cell.
        s.ask_detour(1, (4, 0))
        time.sleep(1.5)
        self.assertNotIn(S.STATE_APPROACHING, s.states)
        self.assertEqual(len(s.nav_goals), 2)
        # On over the top, into the cell after, still up (a long tile).
        s.walk_to(3.0)
        time.sleep(1.5)
        self.assertEqual(s.gaits, [G.GAIT_NORMAL, G.GAIT_TERRAIN],
                         'gait changed while up on the tile')

        # 3. Down and level, but a prop stands in this cell.
        # The level walk after the descent is 0.5 m, well over
        # terrain_level_m (0.30) whatever the loop's timing.
        s.pitch = 0.45
        time.sleep(0.6)
        s.pitch = 0.0
        time.sleep(0.6)
        s.walk_to(3.5, speed=0.2)
        time.sleep(1.5)
        self.assertEqual(s.gaits, [G.GAIT_NORMAL, G.GAIT_TERRAIN],
                         'gait changed in a cell with props')
        self.assertEqual(s.nav_cancelled, 0)

        # 4. No prop: stop, ordinary gait, the same goal again.
        s.publish_map(prop_in_3_0=False)
        self.assertTrue(s.wait(lambda: len(s.gaits) == 3), 'no gait request')
        self.assertEqual(s.gaits[-1], G.GAIT_NORMAL)
        self.assertTrue(s.wait(lambda: len(s.nav_goals) == 3), 'not resumed')
        self.assertEqual(s.nav_cancelled, 1)
        self.assertEqual(s.nav_goals[2], pytest.approx((3 * PITCH, 0.0)))
        self.assertGreaterEqual(s.nav_times[2] - s.gait_times[2],
                                SETTLE_S - 0.2)
        self.assertEqual(set(s.states), {S.STATE_PAUSED, S.STATE_EXPLORING})

        # 5b. Off the terrain: not back to (1, 0), where the robot started;
        # yes to (4, 0), which it has not explored.
        s.ask_detour(2, (1, 0))
        time.sleep(1.5)
        self.assertNotIn(S.STATE_APPROACHING, s.states)
        self.assertEqual(len(s.nav_goals), 3)
        s.ask_detour(3, (4, 0))
        self.assertTrue(s.wait(lambda: S.STATE_APPROACHING in s.states),
                        'detour to a new cell not accepted')
        self.assertTrue(s.wait(lambda: len(s.nav_goals) == 4))
        self.assertEqual(s.nav_goals[3], pytest.approx((4 * PITCH, 0.0),
                                                       abs=0.6))
        s.reach.set()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
