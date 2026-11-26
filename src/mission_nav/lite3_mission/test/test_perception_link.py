"""
Perception to mission_nav: every hint kind reaches the stack (2026-11-25).

Launches mission_nav.launch.py as on the robot (no robot, no simulation),
publishes one hint of each kind on /perception/hints as perception's
reporter does (contract QoS, arena frame, current stamp) and an attention
request on /perception/attention, and checks what comes out:

- stairs -> /mission_nav/stairs_cells;
- uneven terrain and slots -> /mission_nav/terrain_cells (slots are crossed
  as terrain, docs/SPEC.md 7.3);
- curtain -> /mission_nav/curtain_sides;
- final boundary (the red tape) -> /mission_nav/final_boundary, with the
  measured tape position, and exploration names that final cell;
- a hint under the 0.6 cut-off -> nothing.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lite3_interfaces.msg import AttentionRequest, Hint
from lite3_mission_nav_common import contract_qos
import pytest
import rclpy
from rcl_interfaces.msg import Log
from sim_helpers import clean_stale_shm
from std_msgs.msg import Float64MultiArray, Int32MultiArray

WAIT_S = 25.0
STARTUP_S = 10.0                    # all nodes up first (staggered start)
HINTS = [  # (id, kind, near, far, position, confidence)
    (11, Hint.KIND_STAIRS, (4, 1), (4, 1), (4.0, 0.6), 0.9),
    (12, Hint.KIND_UNEVEN_TERRAIN, (1, 2), (1, 2), (1.02, 2.04), 0.8),
    (13, Hint.KIND_SLOTS, (2, 0), (2, 0), (2.04, 0.0), 0.7),
    (14, Hint.KIND_CURTAIN, (1, 0), (1, 1), (1.02, 0.51), 0.85),
    (15, Hint.KIND_FINAL_BOUNDARY, (5, 2), (6, 2), (5.6, 2.07), 0.75),
    (16, Hint.KIND_SLOTS, (3, 2), (3, 2), (3.06, 2.04), 0.55),   # cut-off
    # The start cell is flat floor, whatever the confidence (run9,
    # 2026-11-26): ignored.
    (17, Hint.KIND_UNEVEN_TERRAIN, (0, 0), (0, 0), (0.0, 0.0), 0.9),
]


@pytest.mark.rostest
def generate_test_description():
    """Launch mission_nav.launch.py with default arguments."""
    clean_stale_shm()
    launch_file = os.path.join(
        get_package_share_directory('lite3_mission'),
        'launch', 'mission_nav.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file)),
        launch_testing.actions.ReadyToTest(),
    ])


def _pairs(data):
    return {(data[k], data[k + 1]) for k in range(0, len(data) - 1, 2)}


class TestPerceptionLink(unittest.TestCase):
    """Hints and attention in, registry topics and logs out."""

    def test_every_hint_kind_arrives(self, proc_info):
        """
        Publish the hints until each output shows them.

        The attention request reaches mission control, which declines it
        here (no robot, so no arena pose): its log line is what is checked.
        """
        rclpy.init()
        node = rclpy.create_node('perception_link_probe')
        got = {}
        logs = []
        for name, kind in (('stairs', Int32MultiArray),
                           ('terrain', Int32MultiArray),
                           ('curtain', Int32MultiArray),
                           ('final', Float64MultiArray)):
            topic = {'stairs': '/mission_nav/stairs_cells',
                     'terrain': '/mission_nav/terrain_cells',
                     'curtain': '/mission_nav/curtain_sides',
                     'final': '/mission_nav/final_boundary'}[name]
            node.create_subscription(
                kind, topic,
                lambda m, n=name: got.__setitem__(n, list(m.data)),
                contract_qos.LATCHED)
        node.create_subscription(
            Log, '/rosout', lambda m: logs.append((m.name, m.msg)), 100)
        hints = node.create_publisher(Hint, '/perception/hints',
                                      contract_qos.HINTS)
        attention = node.create_publisher(
            AttentionRequest, '/perception/attention', contract_qos.ATTENTION)

        def publish():
            stamp = node.get_clock().now().to_msg()
            for hid, kind, near, far, pos, conf in HINTS:
                h = Hint()
                h.header.frame_id = 'arena'
                h.header.stamp = stamp
                h.hint_id, h.kind, h.confidence = hid, kind, conf
                h.near_cell_x, h.near_cell_y = near
                h.far_cell_x, h.far_cell_y = far
                h.position.x, h.position.y = pos
                hints.publish(h)
            a = AttentionRequest()
            a.header.frame_id = 'arena'
            a.header.stamp = stamp
            a.request_id, a.type, a.priority = 21, \
                AttentionRequest.TYPE_SECOND_VIEW, 1
            a.has_target, a.cell_x, a.cell_y = True, 2, 2
            a.reason = 'link test'
            attention.publish(a)

        def done():
            return {(1, 2), (2, 0)} <= _pairs(got.get('terrain', [])) and \
                'stairs' in got and 'curtain' in got and 'final' in got and \
                any('final cell (5, 2)' in m for n, m in logs
                    if n == 'exploration') and \
                any('attention 21' in m for n, m in logs
                    if n == 'mission_control') and \
                any('hint 17' in m for n, m in logs
                    if n == 'stairs_registry')

        start = time.monotonic() + STARTUP_S
        while time.monotonic() < start:
            rclpy.spin_once(node, timeout_sec=0.1)
        end = time.monotonic() + WAIT_S
        last = 0.0
        try:
            while time.monotonic() < end and not done():
                if time.monotonic() - last > 1.0:
                    last = time.monotonic()
                    publish()
                rclpy.spin_once(node, timeout_sec=0.1)
            summary = f'outputs {got}; logs ' + str(
                [m for n, m in logs if 'hint' in m or 'final' in m
                 or 'attention' in m or 'terrain' in m][:20])
            print(summary)
            self.assertEqual(_pairs(got.get('stairs', [])), {(4, 1)},
                             summary)
            self.assertEqual(_pairs(got.get('terrain', [])),
                             {(1, 2), (2, 0)}, summary)
            self.assertEqual(got.get('curtain'), [1, 0, 1, 1], summary)
            self.assertEqual(got.get('final'),
                             [5.0, 2.0, 6.0, 2.0, 5.6, 2.07], summary)
            self.assertTrue(any('final cell (5, 2)' in m for n, m in logs
                                if n == 'exploration'), summary)
            self.assertTrue(any('attention 21' in m for n, m in logs
                                if n == 'mission_control'), summary)
            self.assertTrue(any('hint 17' in m and 'the start cell' in m
                                for n, m in logs if n == 'stairs_registry'),
                            summary)
            self.assertFalse(any('ignored' in m for n, m in logs
                                 if n == 'mission_control'), summary)
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has stopped."""

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info)
