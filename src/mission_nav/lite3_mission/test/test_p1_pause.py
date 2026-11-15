"""
SLAM pause toggle on the lab_walk bag (stairs crossing needs it, spec 2.7).

Replays the first part of the bag through mission_nav_bag.launch.py. At
PAUSE_AT_S of bag time it calls /slam_toolbox/pause_new_measurements, checks
that slam_toolbox stops adding scans (no /pose, /map content unchanged) while
TF map -> base_link stays available, then calls it again and checks that
scans are processed and the map changes. A scan counts as processed while
paused if its /pose arrives between SETTLE_S after the pause call and EDGE_S
before the resume call, or if the scan was taken between EDGE_S after the
pause call and EDGE_S before the resume call. The pause state is read from the
slam_toolbox parameter paused_new_measurements. Skipped without the bag,
which does not pass.
"""

import hashlib
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
import launch
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from nav_msgs.msg import OccupancyGrid
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from slam_toolbox.srv import Pause
from tf2_ros import Buffer, TransformException, TransformListener

BAG = os.path.expanduser(os.environ.get(
    'LITE3_LAB_WALK_BAG', '~/bags/lite3_20261111_113315'))
BAG_TOPICS = ['/livox/points', '/leg_odom2', '/imu/data', '/tf_static']
BAG_START_DELAY_S = 4.0
PAUSE_AT_S = 60.0          # bag time; the robot walks and turns throughout
SETTLE_S = 5.0             # let an in-flight scan and map update finish
EDGE_S = 0.5               # scan period plus delivery latency at each edge
RESUME_AT_S = 90.0
CHECK_UNTIL_S = 120.0
SAMPLE_PERIOD_S = 0.1
MAX_TF_AGE_S = 0.5
TF_PASS_FRACTION = 0.95
WALL_TIMEOUT_S = 200.0
SERVICE_TIMEOUT_S = 5.0
BAG_PRESENT = os.path.isfile(os.path.join(BAG, 'metadata.yaml'))


@pytest.mark.rostest
def generate_test_description():
    """Launch mission_nav with sim time and play the bag after a delay."""
    actions = []
    if BAG_PRESENT:
        launch_file = os.path.join(
            get_package_share_directory('lite3_mission'),
            'launch', 'mission_nav_bag.launch.py')
        actions = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file)),
            TimerAction(period=BAG_START_DELAY_S, actions=[ExecuteProcess(
                cmd=['ros2', 'bag', 'play', BAG, '--clock', '--topics',
                     *BAG_TOPICS],
                output='log')]),
        ]
    actions.append(launch_testing.actions.ReadyToTest())
    return launch.LaunchDescription(actions)


def _digest(grid: OccupancyGrid) -> str:
    info = grid.info
    head = f'{info.width}x{info.height}@{info.origin.position.x:.4f},' \
           f'{info.origin.position.y:.4f}'.encode()
    return hashlib.sha1(head + bytes(b & 0xFF for b in grid.data)).hexdigest()


class TestPause(unittest.TestCase):
    """Toggle the pause during the replay."""

    def test_pause_toggle(self):
        """Pause stops mapping but not TF; second call resumes mapping."""
        if not BAG_PRESENT:
            self.skipTest(f'lab_walk bag not found at {BAG} '
                          '(set LITE3_LAB_WALK_BAG); a skip is not a pass')
        rclpy.init()
        node = rclpy.create_node(
            'p1_pause_probe',
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        try:
            self._run(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    def _call(self, node, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S),
                        f'{client.srv_name} not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future,
                                         timeout_sec=SERVICE_TIMEOUT_S)
        self.assertTrue(future.done(), f'{client.srv_name} timed out')
        return future.result()

    def _paused(self, node, params) -> bool:
        res = self._call(node, params,
                         GetParameters.Request(names=['paused_new_measurements']))
        return res.values[0].bool_value

    def _run(self, node):
        buffer = Buffer()
        TransformListener(buffer, node)
        maps, poses = [], []
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(
            OccupancyGrid, '/map',
            lambda m: maps.append((node.get_clock().now(), _digest(m))),
            map_qos)
        node.create_subscription(
            PoseWithCovarianceStamped, '/pose',
            lambda m: poses.append(
                (node.get_clock().now(), Time.from_msg(m.header.stamp))), 10)
        pause = node.create_client(Pause,
                                   '/slam_toolbox/pause_new_measurements')
        params = node.create_client(GetParameters,
                                    '/slam_toolbox/get_parameters')

        t0 = None
        phase = 'before'
        statuses = []
        tf_samples = tf_ok = 0
        last_sample = None
        pause_t = resume_t = None
        deadline = time.monotonic() + WALL_TIMEOUT_S
        while time.monotonic() < deadline and phase != 'done':
            rclpy.spin_once(node, timeout_sec=0.02)
            now = node.get_clock().now()
            if now.nanoseconds == 0:
                continue
            t0 = t0 or now
            bag_s = (now - t0).nanoseconds * 1e-9
            if phase == 'before' and bag_s >= PAUSE_AT_S:
                self.assertFalse(self._paused(node, params),
                                 'paused before the first call')
                statuses.append(self._call(node, pause, Pause.Request()).status)
                self.assertTrue(self._paused(node, params),
                                'not paused after the first call')
                pause_t = node.get_clock().now()
                phase = 'paused'
            elif phase == 'paused' and bag_s >= RESUME_AT_S:
                # The pause window ends when the resume request is sent:
                # /pose from scans processed after it can arrive while we
                # still wait for the replies.
                resume_t = node.get_clock().now()
                statuses.append(self._call(node, pause, Pause.Request()).status)
                self.assertFalse(self._paused(node, params),
                                 'still paused after the second call')
                phase = 'resumed'
            elif phase == 'resumed' and bag_s >= CHECK_UNTIL_S:
                phase = 'done'
            if phase == 'paused' and \
                    (now - pause_t).nanoseconds * 1e-9 >= SETTLE_S and \
                    (last_sample is None or
                     (now - last_sample).nanoseconds >= SAMPLE_PERIOD_S * 1e9):
                last_sample = now
                tf_samples += 1
                try:
                    tf = buffer.lookup_transform('map', 'base_link', Time())
                    age = (now - Time.from_msg(tf.header.stamp)).nanoseconds
                    tf_ok += age * 1e-9 <= MAX_TF_AGE_S
                except TransformException:
                    pass

        self.assertEqual(phase, 'done', f'replay did not finish (phase {phase})')
        settle = pause_t + Duration(seconds=SETTLE_S)
        edge = Duration(seconds=EDGE_S)

        def in_pause(t):
            # Arrival window: after in-flight work settles, until just before
            # the resume request (a scan in flight then is legitimately
            # accepted once the pause lifts).
            return settle <= t <= resume_t - edge

        def taken_in_pause(stamp):
            return pause_t + edge <= stamp <= resume_t - edge

        paused_maps = {d for t, d in maps if in_pause(t)}
        paused_poses = [(t, s) for t, s in poses
                        if in_pause(t) or taken_in_pause(s)]
        after_maps = {d for t, d in maps if t > resume_t}
        after_poses = [t for t, _ in poses if t > resume_t]
        before_maps = [d for t, d in maps if t <= settle]
        print(f'pause: status={statuses} maps in pause={len(paused_maps)} '
              f'distinct, poses in pause={len(paused_poses)}, '
              f'tf {tf_ok}/{tf_samples}, poses after resume={len(after_poses)}, '
              f'distinct maps after resume={len(after_maps)}', flush=True)
        detail = ', '.join(
            f'arrived {(t - pause_t).nanoseconds * 1e-9:+.2f} s, scan stamp '
            f'{(s - pause_t).nanoseconds * 1e-9:+.2f} s after the pause call'
            for t, s in paused_poses)
        self.assertEqual(len(paused_poses), 0,
                         f'scans processed while paused: {detail}')
        self.assertLessEqual(len(paused_maps), 1, 'map changed while paused')
        self.assertGreater(tf_samples, 0)
        self.assertGreater(tf_ok / tf_samples, TF_PASS_FRACTION,
                           f'TF available for {tf_ok}/{tf_samples} while paused')
        self.assertGreater(len(after_poses), 0, 'no scans processed after resume')
        reference = before_maps[-1] if before_maps else None
        self.assertTrue(after_maps - {reference} - paused_maps,
                        'map did not change after resume')
