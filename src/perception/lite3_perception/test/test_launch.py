"""P0 gate: all six perception nodes are alive 10 s after launch."""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.events.process import ProcessExited
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy

NODE_NAMES = {'detector', 'lidar_fusion', 'qr_reader', 'scene_query',
              'reporter', 'scoring_client'}
ALIVE_AFTER_S = 10.0
DISCOVERY_TIMEOUT_S = 10.0


@pytest.mark.rostest
def generate_test_description():
    """Launch perception.launch.py with default arguments."""
    launch_file = os.path.join(
        get_package_share_directory('lite3_perception'),
        'launch', 'perception.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'dry_run': 'true',
                              'vlm_mode': 'disabled'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestNodesAlive(unittest.TestCase):
    """Checks while the launch is running."""

    @classmethod
    def setUpClass(cls):
        """Start a probe node for graph queries."""
        rclpy.init()
        cls.probe = rclpy.create_node('p0_launch_probe')

    @classmethod
    def tearDownClass(cls):
        """Shut the probe node down."""
        cls.probe.destroy_node()
        rclpy.shutdown()

    def test_all_nodes_alive_after_10s(self, proc_info):
        """Six processes running and six nodes in the graph after 10 s."""
        time.sleep(ALIVE_AFTER_S)

        processes = proc_info.processes()
        self.assertEqual(len(processes), len(NODE_NAMES))
        exited = [p.process_details['name'] for p in processes
                  if isinstance(proc_info[p], ProcessExited)]
        self.assertEqual(exited, [], f'processes exited: {exited}')
        # Every node gets the publishing mode (publication_mode default).
        modes = {p.process_details['name']:
                 p.process_details['env'].get('RMW_FASTRTPS_PUBLICATION_MODE')
                 for p in processes}
        self.assertEqual(set(modes.values()), {'SYNCHRONOUS'}, modes)

        deadline = time.monotonic() + DISCOVERY_TIMEOUT_S
        found = set()
        while time.monotonic() < deadline:
            rclpy.spin_once(self.probe, timeout_sec=0.1)
            found = set(self.probe.get_node_names()) & NODE_NAMES
            if found == NODE_NAMES:
                break
        self.assertEqual(found, NODE_NAMES)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has shut down."""

    def test_exit_codes(self, proc_info):
        """Every node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
