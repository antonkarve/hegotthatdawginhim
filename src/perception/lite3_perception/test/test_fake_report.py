"""
P0 gate G8: per-task reports and markers, locally, with the fake report on.

Same output the G6 HUMAN test checks on the laptop over RI_network: one
Report per task, M03 as DRY_RUN in cell (1, 0), and its marker in arena.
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
from lite3_interfaces.msg import Report
from lite3_perception.contract_qos import REPORT_MARKERS, REPORTS
import pytest
import rclpy
from visualization_msgs.msg import Marker, MarkerArray

TASK_IDS = ['M01', 'M02', 'M03', 'M04', 'M05']
TIMEOUT_S = 15.0


@pytest.mark.rostest
def generate_test_description():
    """Launch perception.launch.py with publish_fake_report:=true."""
    launch_file = os.path.join(
        get_package_share_directory('lite3_perception'),
        'launch', 'perception.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'publish_fake_report': 'true',
                              'dry_run': 'true',
                              'vlm_mode': 'disabled'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFakeReport(unittest.TestCase):
    """Late subscribers receive the latched reports and markers."""

    @classmethod
    def setUpClass(cls):
        """Start a probe node."""
        rclpy.init()
        cls.probe = rclpy.create_node('p0_fake_report_probe')

    @classmethod
    def tearDownClass(cls):
        """Shut the probe node down."""
        cls.probe.destroy_node()
        rclpy.shutdown()

    def _spin_until(self, condition, timeout_s=TIMEOUT_S):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not condition():
            rclpy.spin_once(self.probe, timeout_sec=0.1)
        return condition()

    def test_reports_and_marker(self):
        """Five reports; M03 DRY_RUN at cell (1, 0); one marker pair for it."""
        # Subscribe late, after the reporter has published (transient local).
        self._spin_until(lambda: False, timeout_s=5.0)
        reports = {}
        markers = []
        self.probe.create_subscription(
            Report, '/reports', lambda m: reports.__setitem__(m.task_id, m),
            REPORTS)
        self.probe.create_subscription(
            MarkerArray, '/reports/markers', markers.append, REPORT_MARKERS)
        self.assertTrue(
            self._spin_until(lambda: len(reports) == len(TASK_IDS)
                             and markers),
            f'got reports {sorted(reports)}, {len(markers)} marker arrays')

        self.assertEqual(sorted(reports), TASK_IDS)
        for task_id, report in reports.items():
            self.assertEqual(report.header.frame_id, 'arena')
            if task_id != 'M03':
                self.assertEqual(report.status, Report.STATUS_NONE)
                self.assertFalse(report.has_cell)

        m03 = reports['M03']
        self.assertEqual(m03.status, Report.STATUS_DRY_RUN)
        self.assertEqual((m03.task_type, m03.scene_type), ('survivor', 'kitchen'))
        self.assertTrue(m03.has_cell)
        self.assertEqual((m03.cell_x, m03.cell_y), (1, 0))
        self.assertAlmostEqual(m03.position.x, 1.02, places=5)
        self.assertAlmostEqual(m03.position.y, 0.0, places=5)

        array = markers[-1].markers
        self.assertEqual(array[0].action, Marker.DELETEALL)
        shapes = [m for m in array[1:] if m.type == Marker.SPHERE]
        texts = [m for m in array[1:] if m.type == Marker.TEXT_VIEW_FACING]
        self.assertEqual((len(shapes), len(texts)), (1, 1))
        self.assertEqual(shapes[0].header.frame_id, 'arena')
        self.assertAlmostEqual(shapes[0].pose.position.x, 1.02, places=5)
        self.assertEqual(texts[0].text, 'M03: dry_run')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has shut down."""

    def test_exit_codes(self, proc_info):
        """Every node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
