"""
Stairs registry: one curtain and one staircase, the most evidence wins.

Run2 of 25 Nov had two curtain hints on adjacent sides of one cell, run4
stairs hints for three cells (owner, 2026-11-25: the candidate with the most
evidence, the sum of accepted confidences, is kept). The registry runs
alone; a probe sends hints and reads /mission_nav/curtain_sides and
/mission_nav/stairs_cells. Each _send streams one hint for 2 s.

Curtain: A, then B with more evidence: B; A again until it has more: A;
B during a push: A kept; B under curtain_min_confidence: nothing.
Stairs (run4): the real (2, -1) for 4 s, then the false (2, -2) for 2 s:
(2, -1) kept.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import Hint, MissionState
from lite3_mission_nav_common import contract_qos
import pytest
import rclpy
from std_msgs.msg import Int32MultiArray

A = ((1, -2), (2, -2))          # run2 hint 2: west side of (2, -2)
B = ((2, -2), (2, -3))          # run2 hint 6: south side of (2, -2)


@pytest.mark.rostest
def generate_test_description():
    """Launch the stairs registry alone."""
    config = os.path.join(get_package_share_directory('lite3_mission'),
                          'config', 'mission_nav.yaml')
    arena = os.path.join(get_package_share_directory('lite3_bringup'),
                         'config', 'arena.yaml')
    registry = launch_ros.actions.Node(
        package='lite3_mission', executable='stairs_registry_node',
        parameters=[config, {'arena_yaml_path': arena}], output='screen')
    return launch.LaunchDescription([
        registry, launch_testing.actions.ReadyToTest()])


def sides(data):
    """Curtain sides from the flat topic data, each sorted."""
    flat = list(data)
    return [tuple(sorted([(flat[k], flat[k + 1]), (flat[k + 2], flat[k + 3])]))
            for k in range(0, len(flat) - 3, 4)]


class TestCurtainLatest(unittest.TestCase):
    """The newest curtain hint replaces the side kept so far."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        n = cls.node = rclpy.create_node('curtain_latest_probe')
        cls.sides = None
        n.create_subscription(
            Int32MultiArray, '/mission_nav/curtain_sides',
            lambda m: setattr(cls, 'sides', sides(m.data)),
            contract_qos.LATCHED)
        cls.hints = n.create_publisher(Hint, '/perception/hints',
                                       contract_qos.HINTS)
        cls.state = n.create_publisher(MissionState, '/mission/state',
                                       contract_qos.MISSION_STATE)
        cls.stairs = None
        n.create_subscription(
            Int32MultiArray, '/mission_nav/stairs_cells',
            lambda m: setattr(cls, 'stairs', list(m.data)),
            contract_qos.LATCHED)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _send(self, hid, side, conf, state, seconds=2.0,
              kind=Hint.KIND_CURTAIN):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.state.publish(MissionState(state=state))
            h = Hint()
            h.header.frame_id = 'arena'
            h.header.stamp = self.node.get_clock().now().to_msg()
            h.hint_id, h.kind, h.confidence = hid, kind, conf
            (h.near_cell_x, h.near_cell_y), (h.far_cell_x, h.far_cell_y) = side
            self.hints.publish(h)
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def test_curtain_with_most_evidence_wins(self):
        """A, B, A, push with B, weak B."""
        explore = MissionState.STATE_EXPLORING
        self._send(2, A, 0.65, explore)
        self.assertEqual(self.sides, [tuple(sorted(A))])
        self._send(6, B, 0.84, explore)
        self.assertEqual(self.sides, [tuple(sorted(B))])
        self._send(2, A, 0.89, explore)
        self.assertEqual(self.sides, [tuple(sorted(A))])
        self._send(6, B, 0.88, MissionState.STATE_PUSHING_CURTAIN)
        self.assertEqual(self.sides, [tuple(sorted(A))])
        self._send(6, B, 0.5, explore)
        self.assertEqual(self.sides, [tuple(sorted(A))])

    def test_stairs_with_most_evidence_wins(self):
        """Run4: the real (2, -1) is kept against the later false (2, -2)."""
        explore = MissionState.STATE_EXPLORING
        real, false = ((2, -1), (2, -1)), ((2, -2), (2, -2))
        self._send(1, real, 0.75, explore, 4.0, Hint.KIND_STAIRS)
        self.assertEqual(self.stairs, [2, -1])
        self._send(12, false, 0.7, explore, 2.0, Hint.KIND_STAIRS)
        self.assertEqual(self.stairs, [2, -1])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
