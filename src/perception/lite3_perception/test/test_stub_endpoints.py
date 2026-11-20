"""
P0 gate G7: the scene_query and scoring_client stubs answer on their topics.

One SceneRequest gives one SceneResult per backend; one TaskSubmission gives
one TaskStatus with status DRY_RUN. With the fake report off, every task is
reported with STATUS_NONE.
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
from lite3_perception.internal_qos import INTERNAL, TASKS
from lite3_perception_interfaces.msg import (
    SceneRequest, SceneResult, TaskStatus, TaskSubmission)
import pytest
import rclpy
from visualization_msgs.msg import Marker, MarkerArray

SCENE_REQUESTS = '/perception/scene_requests'
SCENE_RESULTS = '/perception/scene_results'
TASK_SUBMISSIONS = '/perception/task_submissions'
TASK_STATUS = '/perception/task_status'
BACKENDS = {'course', 'cloud'}
TIMEOUT_S = 15.0


@pytest.mark.rostest
def generate_test_description():
    """Launch perception.launch.py with dry_run (nothing is sent)."""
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


class TestStubEndpoints(unittest.TestCase):
    """Round trips through the scene_query and scoring_client stubs."""

    @classmethod
    def setUpClass(cls):
        """Start a probe node."""
        rclpy.init()
        cls.probe = rclpy.create_node('p0_endpoint_probe')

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

    def test_scene_request_gives_one_result_per_backend(self):
        """Each backend answers once, echoing the request id and cell."""
        results = []
        self.probe.create_subscription(
            SceneResult, SCENE_RESULTS, results.append, INTERNAL)
        pub = self.probe.create_publisher(SceneRequest, SCENE_REQUESTS, INTERNAL)
        self.assertTrue(self._spin_until(
            lambda: pub.get_subscription_count() > 0),
            'scene_query is not subscribed to scene_requests')

        request = SceneRequest(request_id=42, cell_x=2, cell_y=-1)
        request.cameras = ['front']
        pub.publish(request)
        self._spin_until(lambda: len(results) >= len(BACKENDS))
        # Allow time for any duplicate answer to arrive.
        self._spin_until(lambda: False, timeout_s=1.0)

        self.assertEqual({r.backend for r in results}, BACKENDS)
        self.assertEqual(len(results), len(BACKENDS))
        for r in results:
            self.assertEqual((r.request_id, r.cell_x, r.cell_y), (42, 2, -1))
            self.assertFalse(r.success)
            self.assertIn('disabled', r.error)

    def test_task_submission_gives_dry_run_status(self):
        """With dry_run, scoring_client answers DRY_RUN and sends nothing."""
        statuses = []
        self.probe.create_subscription(
            TaskStatus, TASK_STATUS, statuses.append, TASKS)
        pub = self.probe.create_publisher(
            TaskSubmission, TASK_SUBMISSIONS, TASKS)
        self.assertTrue(self._spin_until(
            lambda: pub.get_subscription_count() > 0),
            'scoring_client is not subscribed to task_submissions')

        pub.publish(TaskSubmission(task_id='M04', task_type='qr',
                                   message='hello'))
        self.assertTrue(self._spin_until(lambda: len(statuses) >= 1),
                        'no TaskStatus received')
        self._spin_until(lambda: False, timeout_s=1.0)

        self.assertEqual(len(statuses), 1)
        self.assertEqual(statuses[0].task_id, 'M04')
        self.assertEqual(statuses[0].status, Report.STATUS_DRY_RUN)

    def test_reports_none_without_fake_report(self):
        """By default every task is reported with STATUS_NONE and no marker."""
        reports = {}
        markers = []
        self.probe.create_subscription(
            Report, '/reports', lambda m: reports.__setitem__(m.task_id, m),
            REPORTS)
        self.probe.create_subscription(
            MarkerArray, '/reports/markers', markers.append, REPORT_MARKERS)
        self.assertTrue(self._spin_until(
            lambda: len(reports) == 5 and markers), 'reports not received')
        self.assertEqual(sorted(reports), ['M01', 'M02', 'M03', 'M04', 'M05'])
        for report in reports.values():
            self.assertEqual(report.status, Report.STATUS_NONE)
            self.assertEqual(report.header.frame_id, 'arena')
        self.assertEqual([m.action for m in markers[-1].markers],
                         [Marker.DELETEALL])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks after the launch has shut down."""

    def test_exit_codes(self, proc_info):
        """Every node exits cleanly on SIGINT."""
        launch_testing.asserts.assertExitCodes(proc_info)
