"""Launch all mission_nav nodes, each with its package's config."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

# (package, executable, config file in that package's config/)
NODES = [
    ('lite3_mission', 'mission_control_node', 'mission_nav.yaml'),
    ('lite3_mission', 'exploration_node', 'mission_nav.yaml'),
    ('lite3_mission', 'stairs_registry_node', 'mission_nav.yaml'),
    ('lite3_mission', 'odom_bridge_node', 'mission_nav.yaml'),
    ('lite3_locomotion', 'locomotion_manager_node', 'locomotion.yaml'),
    ('lite3_locomotion', 'stairs_behaviour_node', 'locomotion.yaml'),
    ('lite3_locomotion', 'curtain_behaviour_node', 'locomotion.yaml'),
    ('lite3_tof', 'tof_node', 'tof.yaml'),
]


def _config(package: str, name: str) -> str:
    return os.path.join(get_package_share_directory(package), 'config', name)


def _remappings(node: str) -> list:
    with open(_config('lite3_mission', 'remappings.yaml')) as f:
        return list(yaml.safe_load(f)[node].items())


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    with_slam = IfCondition(LaunchConfiguration('slam'))
    sim_time = {'use_sim_time': use_sim_time}
    actions = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (true for bag replay)'),
        DeclareLaunchArgument(
            'robot_output', default_value='false',
            description='Let locomotion_manager command the real robot '
                        '(owner only, HUMAN tests; P2-D1)'),
        DeclareLaunchArgument(
            'locomotion_overrides',
            default_value=_config('lite3_locomotion', 'locomotion.yaml'),
            description='Extra parameter file for locomotion_manager, '
                        'applied after locomotion.yaml (HUMAN-test settings '
                        'such as send_moving_mode); cannot enable robot output'),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Start the height slice and slam_toolbox'),
    ]
    arena_yaml = {'arena_yaml_path': os.path.join(
        get_package_share_directory('lite3_bringup'), 'config', 'arena.yaml')}
    robot_output = {'robot_output_enabled': ParameterValue(
        LaunchConfiguration('robot_output'), value_type=bool)}
    for package, executable, config in NODES:
        # robot_output comes last so an override file cannot enable output.
        extra = [LaunchConfiguration('locomotion_overrides'), robot_output] \
            if executable == 'locomotion_manager_node' else []
        if executable in ('exploration_node', 'mission_control_node'):
            extra = [arena_yaml]
        actions.append(Node(
            package=package,
            executable=executable,
            parameters=[_config(package, config), sim_time] + extra,
            output='screen',
        ))
    actions.append(Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        parameters=[_config('lite3_locomotion', 'twist_mux.yaml'), sim_time],
        remappings=_remappings('twist_mux'),
        output='screen',
    ))
    actions.append(Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        parameters=[_config('lite3_mission', 'slice.yaml'), sim_time],
        remappings=_remappings('pointcloud_to_laserscan'),
        condition=with_slam,
        output='screen',
    ))
    actions.append(Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[_config('lite3_mission', 'slam.yaml'), sim_time],
        condition=with_slam,
        output='screen',
    ))
    return LaunchDescription(actions)
