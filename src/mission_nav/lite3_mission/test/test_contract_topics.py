"""
P0 gates G5-G7: contract topic endpoints, late PAUSED state, no velocity.

Runs the full mission_nav launch with a probe node. Depth is not exchanged
through discovery, so it is checked by lite3_mission_nav_common's
test_contract_qos.py instead.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from lite3_interfaces.msg import MissionState
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sim_helpers import clean_stale_shm

DISCOVERY_TIMEOUT_S = 10.0
UNKNOWN_NODE = '_NODE_NAME_UNKNOWN_'   # rmw placeholder before discovery
LATE_SUBSCRIBE_AFTER_S = 5.0
STATE_RECEIVE_TIMEOUT_S = 5.0
NO_VELOCITY_WINDOW_S = 10.0
VELOCITY_TOPICS = ['/cmd_vel/behaviour', '/cmd_vel/nav', '/cmd_vel/mux']

RELIABLE = ReliabilityPolicy.RELIABLE
TRANSIENT_LOCAL = DurabilityPolicy.TRANSIENT_LOCAL
VOLATILE = DurabilityPolicy.VOLATILE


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


class TestContractTopics(unittest.TestCase):
    """Checks while the launch is running."""

    @classmethod
    def setUpClass(cls):
        """Start a probe node."""
        rclpy.init()
        cls.probe = rclpy.create_node('p0_contract_probe')

    @classmethod
    def tearDownClass(cls):
        """Shut the probe node down."""
        cls.probe.destroy_node()
        rclpy.shutdown()

    def _wait_for_endpoints(self, query, topic):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT_S
        infos = []
        while time.monotonic() < deadline:
            rclpy.spin_once(self.probe, timeout_sec=0.1)
            infos = [i for i in query(topic)
                     if i.node_name != self.probe.get_name()]
            # An endpoint can be discovered before its node's name arrives
            # (ros_discovery_info); wait until every name is known.
            if infos and all(i.node_name != UNKNOWN_NODE for i in infos):
                break
        return infos

    def _assert_single(self, infos, node, reliability, durability):
        self.assertEqual([i.node_name for i in infos], [node])
        self.assertEqual(infos[0].qos_profile.reliability, reliability)
        self.assertEqual(infos[0].qos_profile.durability, durability)

    def test_g5_mission_state_publisher(self):
        """One /mission/state publisher, reliable and transient local."""
        infos = self._wait_for_endpoints(
            self.probe.get_publishers_info_by_topic, '/mission/state')
        self._assert_single(infos, 'mission_control', RELIABLE,
                            TRANSIENT_LOCAL)

    def test_g5_hints_subscriber(self):
        """
        Hints subscribers are reliable and volatile.

        mission_control, and since 2026-11-23 the stairs registry, which
        turns stairs hints into stairs cells.
        """
        deadline = time.monotonic() + DISCOVERY_TIMEOUT_S
        infos = []
        while time.monotonic() < deadline and len(infos) < 2:
            infos = self._wait_for_endpoints(
                self.probe.get_subscriptions_info_by_topic,
                '/perception/hints')
        self.assertEqual(sorted(i.node_name for i in infos),
                         ['mission_control', 'stairs_registry'])
        for i in infos:
            self.assertEqual(i.qos_profile.reliability, RELIABLE)
            self.assertEqual(i.qos_profile.durability, VOLATILE)

    def test_g5_attention_subscriber(self):
        """mission_control subscribes to attention, reliable, transient local."""
        infos = self._wait_for_endpoints(
            self.probe.get_subscriptions_info_by_topic,
            '/perception/attention')
        self._assert_single(infos, 'mission_control', RELIABLE,
                            TRANSIENT_LOCAL)

    def test_g6_late_subscriber_gets_paused(self):
        """A subscriber created after start-up receives STATE_PAUSED."""
        time.sleep(LATE_SUBSCRIBE_AFTER_S)
        received = []
        qos = QoSProfile(depth=1, reliability=RELIABLE,
                         durability=TRANSIENT_LOCAL)
        sub = self.probe.create_subscription(
            MissionState, '/mission/state', received.append, qos)
        try:
            deadline = time.monotonic() + STATE_RECEIVE_TIMEOUT_S
            while not received and time.monotonic() < deadline:
                rclpy.spin_once(self.probe, timeout_sec=0.1)
        finally:
            self.probe.destroy_subscription(sub)
        self.assertTrue(received, 'no MissionState received')
        self.assertEqual(received[-1].state, MissionState.STATE_PAUSED)

    def test_g7_no_velocity_output(self):
        """No message on any velocity topic during the window."""
        received = {topic: 0 for topic in VELOCITY_TOPICS}
        subs = []
        for topic in VELOCITY_TOPICS:
            def count(_msg, topic=topic):
                received[topic] += 1
            subs.append(self.probe.create_subscription(
                Twist, topic, count, 10))
        try:
            deadline = time.monotonic() + NO_VELOCITY_WINDOW_S
            while time.monotonic() < deadline:
                rclpy.spin_once(self.probe, timeout_sec=0.1)
        finally:
            for sub in subs:
                self.probe.destroy_subscription(sub)
        self.assertEqual(received, {topic: 0 for topic in VELOCITY_TOPICS})


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has shut down."""

    def test_exit_codes(self, proc_info):
        """Every node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
