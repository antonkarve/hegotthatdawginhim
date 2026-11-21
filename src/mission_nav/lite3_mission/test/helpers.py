"""Setup shared by the lite3_mission launch tests (not collected by pytest)."""

from contextlib import contextmanager
import os
from typing import Iterator, List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_ros.actions
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener

# lab_walk bag (spec section 7, bags table); not in git.
BAG = os.path.expanduser(os.environ.get(
    'LITE3_LAB_WALK_BAG', '~/bags/lite3_20261111_113315'))
BAG_TOPICS = ['/livox/points', '/leg_odom2', '/imu/data', '/tf_static']
BAG_START_DELAY_S = 4.0
BAG_PRESENT = os.path.isfile(os.path.join(BAG, 'metadata.yaml'))
BAG_SKIP_REASON = (f'lab_walk bag not found at {BAG} '
                   '(set LITE3_LAB_WALK_BAG); a skip is not a pass')

# Robot clock offset seen in the bag (spec section 2.11).
ROBOT_CLOCK_BEHIND_S = 1794393761.66


def _share(*parts: str) -> str:
    return os.path.join(get_package_share_directory('lite3_mission'), *parts)


def bag_replay_description() -> Tuple[launch.LaunchDescription,
                                      Optional[ExecuteProcess]]:
    """Launch mission_nav with sim time and play the bag after a delay."""
    actions: List = []
    bag_play = None
    if BAG_PRESENT:
        bag_play = ExecuteProcess(
            cmd=['ros2', 'bag', 'play', BAG, '--clock', '--topics',
                 *BAG_TOPICS],
            output='log')
        # Optional parameter file for the lite3_mission nodes (e.g.
        # odom_source: scan for an AI-gait recording); unset for the gates.
        overrides = os.environ.get('LITE3_MISSION_OVERRIDES')
        args = {'mission_overrides': overrides}.items() if overrides else None
        actions = [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                _share('launch', 'mission_nav_bag.launch.py')),
                launch_arguments=args),
            TimerAction(period=BAG_START_DELAY_S, actions=[bag_play]),
        ]
    actions.append(launch_testing.actions.ReadyToTest())
    return launch.LaunchDescription(actions), bag_play


@contextmanager
def sim_time_probe(name: str) -> Iterator[Node]:
    """Yield a probe node on sim time; shut rclpy down afterwards."""
    rclpy.init()
    node = rclpy.create_node(
        name, parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def odom_bridge_description() -> launch.LaunchDescription:
    """Launch only the odom_bridge node with its package config."""
    node = launch_ros.actions.Node(
        package='lite3_mission', executable='odom_bridge_node',
        parameters=[_share('config', 'mission_nav.yaml')], output='screen')
    return launch.LaunchDescription([
        node, launch_testing.actions.ReadyToTest()])


class OdomBridgeProbe:
    """Mixin for unittest classes: fake robot inputs, bridge outputs, TF."""

    PROBE_NAME = 'odom_bridge_probe'

    @classmethod
    def setUpClass(cls):
        """Create the probe node, publishers and TF listener."""
        rclpy.init()
        cls.node = rclpy.create_node(cls.PROBE_NAME)
        cls.odom_pub = cls.node.create_publisher(Odometry, '/leg_odom2', 10)
        cls.imu_pub = cls.node.create_publisher(Imu, '/imu/data', 10)
        cls.received = []
        cls.node.create_subscription(
            Odometry, '/mission_nav/odom', cls.received.append, 10)
        cls.buffer = Buffer()
        cls.listener = TransformListener(cls.buffer, cls.node)

    @classmethod
    def tearDownClass(cls):
        """Shut the probe down."""
        cls.node.destroy_node()
        rclpy.shutdown()
