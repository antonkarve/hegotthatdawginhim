"""Setup shared by the P3 closed-loop simulation tests (not collected)."""

import glob
import math
import os
import subprocess
import tempfile
import time
from typing import List, Optional, Tuple

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)
from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import OccupancyGrid
import launch
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from lite3_interfaces.msg import MissionState
from lite3_mission.core.grid import dilate
from lite3_mission_nav_common import contract_qos
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int32
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
PITCH = 1.02
START_RETRY_S = 90.0
RUN_LIMIT_S = 360.0             # G6: the run length (booklet p. 4)
FIRST_GOAL_LIMIT_S = 60.0       # G5
LIMITS = (0.3, 0.15, 0.5)       # locomotion manager limits (P2)


def sim_description(arena: str,
                    final_cell: Optional[Tuple[int, int]] = None,
                    allowed: Optional[List[Tuple[int, int]]] = None,
                    keepout: Optional[List[Tuple[int, int]]] = None,
                    robot_env: Optional[dict] = None,
                    odom_source: Optional[str] = None,
                    slice_on: bool = False,
                    gz: bool = False,
                    gz_camera: bool = False,
                    competition: bool = False,
                    gz_side_cameras: str = '',
                    terrain_scripted: bool = False
                    ) -> launch.LaunchDescription:
    """
    Launch the fake robot and mission_nav with output to the fake robot.

    The arena's final cell is configured (final_cell fallback), as on the
    robot until opening detection is reliable (owner, 2026-11-20). Known
    lab layouts pass allowed cells and keepout cells, as config/arena_lab.yaml
    does on the robot; robot_env selects fake robot models (fake_robot.py);
    odom_source sets odom_bridge's position source ('leg' or 'scan');
    slice_on runs the height slice (with the fake robot's 3D cloud,
    FAKE_ROBOT_3D) instead of taking its 2D scan; gz renders the sensors
    in Gazebo (gz_world.py; needs FAKE_ROBOT_3D in robot_env), gz_camera
    adds the front camera, gz_side_cameras (a mount file in perception's
    extrinsics format) the side cameras.

    competition=True is a competition run on a competition-shaped arena
    (3 x 5 cells plus the final cell): nothing about the layout is
    configured, and the final cell comes from the arena-shape rule. For the
    other arenas, which have another shape, that rule is switched off.

    terrain_scripted=True closes terrain cells to Nav2 and crosses them by
    the scripted terrain behaviour (plan P5-D3), as before 2026-11-26;
    the default drives through them (config/mission_nav.yaml).
    """
    clean_stale_shm()
    import arenas
    overrides = os.path.join(tempfile.mkdtemp(prefix='p3_sim_'),
                             'mission_overrides.yaml')
    if competition:
        if final_cell or allowed or keepout:
            raise ValueError('a competition run takes no layout settings')
        text = 'exploration:\n  ros__parameters:\n    final_cell_set: false\n'
    else:
        i, j = final_cell or getattr(arenas, arena)().final_cell()
        text = ('exploration:\n  ros__parameters:\n'
                f'    final_cell_set: true\n    final_cell: [{i}, {j}]\n'
                '    arena_block_short_cells: 0\n')
    if allowed:
        flat = ', '.join(str(v) for c in allowed for v in c)
        text += f'    allowed_cells_set: true\n    allowed_cells: [{flat}]\n'
    if terrain_scripted:
        text += '    terrain_drive_through: false\n'
    registry = ''
    if keepout:
        flat = ', '.join(str(v) for c in keepout for v in c)
        registry += ('    lab_keepout_set: true\n'
                     f'    lab_keepout_cells: [{flat}]\n')
    if terrain_scripted:
        registry += '    terrain_keepout: true\n'
        text += ('mission_control:\n  ros__parameters:\n'
                 '    terrain_drive_through: false\n')
    if registry:
        text += 'stairs_registry:\n  ros__parameters:\n' + registry
    if odom_source:
        text += ('odom_bridge:\n  ros__parameters:\n'
                 f'    odom_source: {odom_source}\n')
    with open(overrides, 'w') as f:
        f.write(text)
    main = os.path.join(get_package_share_directory('lite3_mission'),
                        'launch', 'mission_nav.launch.py')
    # As on the robot: no motion without locomotion_manager's heartbeat.
    robot_env = dict(robot_env or {}, FAKE_ROBOT_HEARTBEAT='1')
    gz_actions = []
    if gz:
        if gz_side_cameras:
            robot_env['FAKE_ROBOT_SIDE_CAMERAS'] = gz_side_cameras
        gz_actions, extra = _gazebo(arena, robot_env, gz_camera,
                                    os.path.dirname(overrides))
        robot_env.update(extra)
    return launch.LaunchDescription(gz_actions + [
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'fake_robot.py'),
                            arena], output='screen',
                       additional_env=robot_env),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(main),
            launch_arguments={
                'robot_output': 'true',
                'slice': 'true' if slice_on else 'false',
                'locomotion_overrides':
                    os.path.join(HERE, 'sim_locomotion.yaml'),
                'mission_overrides': overrides}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def _gazebo(arena: str, robot_env: dict, camera: bool, out_dir: str):
    """Return (Gazebo server and bridge actions, fake robot env additions)."""
    import gz_world
    from launch_ros.actions import Node
    side = gz_world.side_mounts_from_env(robot_env)
    sdf = gz_world.write_world(out_dir, gz_world.world_from_env(
        arena, robot_env), camera=camera,
        props=gz_world.props_from_env(robot_env), side=side,
        wall_rgb=robot_env.get('FAKE_ROBOT_WALL_RGB', gz_world.WALL_RGB))
    env = gz_world.gz_env(
        os.path.join(get_package_prefix('lite3_sim'), 'lib', 'lite3_sim'),
        f'lite3_sim_{os.getpid()}')
    actions = [
        ExecuteProcess(cmd=['ign', 'gazebo', '-s', '-r', '-v', '2', sdf],
                       output='screen', additional_env=env,
                       sigterm_timeout='5'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=gz_world.bridge_args(camera, side), output='screen',
             additional_env=env),
    ]
    extra = {'FAKE_ROBOT_GZ': '1'}
    if camera:
        extra['FAKE_ROBOT_GZ_CAMERA'] = '1'
    return actions, extra


def _shm_in_use() -> bool:
    """Return whether another process has a Fast DDS shared-memory file mapped."""
    me = os.getpid()
    for pid in os.listdir('/proc'):
        if not pid.isdigit() or int(pid) == me:
            continue
        try:
            with open(f'/proc/{pid}/maps') as f:
                if 'fastrtps_' in f.read():
                    return True
        except OSError:
            continue                    # gone, or another user's process
    return False


def clean_stale_shm() -> None:
    """
    Remove Fast DDS shared-memory files left by killed processes.

    Only with the shared-memory-only profile of this section's tools
    (mirrored WSL, src/mission_nav/CLAUDE.md), and only when no other
    process has such a file mapped, i.e. no other ROS process is running.
    A node killed at the end of one launch test leaves port files that
    `fastdds shm clean` does not always remove; the nodes of a later test
    then fail to open a port ("Failed init_port ... open_and_lock_file
    failed") and cannot hear each other (seen 2026-11-23: "arena frame not
    published yet"; 2026-11-25: six start-ups lost in one suite run).
    """
    if 'shm_only' not in os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', ''):
        return
    try:
        subprocess.run(['fastdds', 'shm', 'clean'], capture_output=True,
                       text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        pass
    if _shm_in_use():
        return
    for path in glob.glob('/dev/shm/fastrtps_*') + \
            glob.glob('/dev/shm/sem.fastrtps_*'):
        try:
            os.remove(path)
        except OSError:
            pass


def cell_of(x: float, y: float) -> Tuple[int, int]:
    """Return the arena cell of a point."""
    return (int(math.floor(x / PITCH + 0.5)), int(math.floor(y / PITCH + 0.5)))


class SimRecord:
    """Everything the simulation tests check, recorded by a probe node."""

    def __init__(self) -> None:
        rclpy.init()
        self.node = rclpy.create_node('p3_sim_probe')
        self.states: List[Tuple[float, int]] = []
        self.poses: List[Tuple[float, float]] = []
        self.yaw = 0.0              # true heading, arena frame
        self.collisions = 0
        self.leg_contacts = 0       # steps with a wall in the rear knees' reach
        self.pipe_faults = 0        # steps over the pipe that break a rule
        self.curtain_passes = 0
        self.collision_poses: List[Tuple[float, float]] = []   # where each run of contact began
        self._collision_t = -1e9
        self.max_cmd = [0.0, 0.0, 0.0]
        self.passed: set = set()
        self.passed_times: List[Tuple[float, int]] = []
        self.final_cell: Optional[Tuple[int, int]] = None
        self.arena_tfs: List = []
        n = self.node
        n.create_subscription(
            TFMessage, '/tf_static', self._tf_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        n.create_subscription(MissionState, '/mission/state', self._state,
                              contract_qos.MISSION_STATE)
        n.create_subscription(Pose2D, '/sim/pose', self._pose, 10)
        n.create_subscription(Int32, '/sim/collisions', self._coll, 10)
        n.create_subscription(Int32, '/sim/leg_contacts', self._legs, 10)
        n.create_subscription(
            Int32, '/sim/pipe_faults',
            lambda m: setattr(self, 'pipe_faults', m.data), 10)
        n.create_subscription(
            Int32, '/sim/curtain_passes',
            lambda m: setattr(self, 'curtain_passes', m.data), 10)
        n.create_subscription(Twist, '/cmd_vel/nav', self._cmd, 10)
        n.create_subscription(MarkerArray, '/mission_nav/exploration/markers',
                              self._markers, 10)
        self.locked = True
        self.lock_time = 0.0
        self.finished_in_final = False
        n.create_subscription(Bool, '/mission_nav/pause', self._lock, 10)
        self.start_client = n.create_client(Trigger, '/mission_nav/start')
        self.stop_client = n.create_client(Trigger, '/mission_nav/stop')
        self.map: Optional[OccupancyGrid] = None
        n.create_subscription(
            OccupancyGrid, '/map', self._map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))

    def close(self) -> None:
        """Destroy the probe and shut rclpy down."""
        self.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds: float) -> None:
        """Process callbacks for a while."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def start(self) -> float:
        """Call /mission_nav/start until it succeeds; return the time."""
        end = time.monotonic() + START_RETRY_S
        while time.monotonic() < end:
            if self.start_client.wait_for_service(timeout_sec=1.0):
                fut = self.start_client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(self.node, fut,
                                                 timeout_sec=5.0)
                if fut.result() is not None and fut.result().success:
                    return time.monotonic()
            self.spin(2.0)
        raise AssertionError('mission_nav did not accept start')

    def stop(self) -> None:
        """Pause the mission through its stop service (lock and PAUSED)."""
        fut = self.stop_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.0)
        if fut.result() is None or not fut.result().success:
            raise AssertionError('mission_nav did not accept stop')

    def wait_for(self, condition, limit_s: float, what: str) -> None:
        """Spin until condition() holds; fail after limit_s."""
        end = time.monotonic() + limit_s
        while not condition():
            if time.monotonic() > end:
                raise AssertionError(f'{what}: not within {limit_s:.0f} s')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def map_bounds(self) -> Tuple[float, float, float, float]:
        """Return the latest map's (x min, y min, x max, y max), map frame."""
        i = self.map.info
        x0, y0 = i.origin.position.x, i.origin.position.y
        return (x0, y0, x0 + i.width * i.resolution,
                y0 + i.height * i.resolution)

    def false_walls(self, truth, tolerance_m: float) -> int:
        """
        Count occupied map pixels farther than tolerance_m from a true wall.

        truth is the world grid (arenas.render); the map frame is taken as
        the world frame, which holds for a start at the world origin facing
        +x, up to SLAM's own error.
        """
        i = self.map.info
        data = np.array(self.map.data, dtype=np.int8).reshape(
            i.height, i.width)
        rows, cols = np.nonzero(data >= 65)
        x = i.origin.position.x + (cols + 0.5) * i.resolution
        y = i.origin.position.y + (rows + 0.5) * i.resolution
        near = dilate(truth.data == 100, tolerance_m / truth.resolution)
        return int((~truth.sample(near, x, y, outside=True)).sum())

    def _map(self, msg) -> None:
        self.map = msg

    def run_until_paused(self, limit_s: float) -> Optional[float]:
        """
        Spin until the run has ended; return when, or None.

        Ended: the state is back to PAUSED after exploring, or the robot has
        stopped in the final cell (FINISHING with the pause lock set, then
        LAUNCH_ALIGN by itself since 2026-11-26).
        """
        end = time.monotonic() + limit_s
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if not self.states or not any(
                    s == MissionState.STATE_EXPLORING
                    for _, s in self.states):
                continue
            last = self.states[-1][1]
            if last == MissionState.STATE_PAUSED:
                return self.states[-1][0]
            if last == MissionState.STATE_FINISHING and self.locked:
                self.finished_in_final = True
                return self.lock_time
            if last == MissionState.STATE_LAUNCH_ALIGN:
                self.finished_in_final = True
                return self.lock_time or self.states[-1][0]
        return None

    def _lock(self, msg) -> None:
        if msg.data and not self.locked:
            self.lock_time = time.monotonic()
        self.locked = msg.data

    def _tf_static(self, msg) -> None:
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'arena':
                self.arena_tfs.append(t)

    def _state(self, msg) -> None:
        self.states.append((time.monotonic(), msg.state))

    def _pose(self, msg) -> None:
        self.poses.append((msg.x, msg.y))
        self.yaw = msg.theta

    def _coll(self, msg) -> None:
        if msg.data > self.collisions:
            now = time.monotonic()
            if now - self._collision_t > 2.0 and self.poses:
                self.collision_poses.append(
                    tuple(round(v, 2) for v in self.poses[-1]))
            self._collision_t = now
        self.collisions = max(self.collisions, msg.data)

    def _legs(self, msg) -> None:
        self.leg_contacts = max(self.leg_contacts, msg.data)

    def _cmd(self, msg) -> None:
        for i, v in enumerate((msg.linear.x, msg.linear.y, msg.angular.z)):
            self.max_cmd[i] = max(self.max_cmd[i], abs(v))

    def _markers(self, msg) -> None:
        for m in msg.markers:
            if m.ns == 'cells':
                for p, c in zip(m.points, m.colors):
                    cell = cell_of(p.x, p.y)
                    if c.g > 0.5 and c.r < 0.5 and cell not in self.passed:
                        self.passed.add(cell)
                        self.passed_times.append((time.monotonic(), cell))
            elif m.ns == 'final':
                self.final_cell = cell_of(m.pose.position.x,
                                          m.pose.position.y)
