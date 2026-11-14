"""Launch all mission_nav nodes, each with its package's config."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# (package, executable, config file in that package's config/)
NODES = [
    ('lite3_mission', 'mission_control_node', 'mission_nav.yaml'),
    ('lite3_mission', 'exploration_node', 'mission_nav.yaml'),
    ('lite3_mission', 'stairs_registry_node', 'mission_nav.yaml'),
    ('lite3_locomotion', 'locomotion_manager_node', 'locomotion.yaml'),
    ('lite3_locomotion', 'stairs_behaviour_node', 'locomotion.yaml'),
    ('lite3_locomotion', 'curtain_behaviour_node', 'locomotion.yaml'),
    ('lite3_tof', 'tof_node', 'tof.yaml'),
]


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    actions = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (true for bag replay)'),
    ]
    for package, executable, config in NODES:
        config_path = os.path.join(
            get_package_share_directory(package), 'config', config)
        actions.append(Node(
            package=package,
            executable=executable,
            parameters=[config_path, {'use_sim_time': use_sim_time}],
            output='screen',
        ))
    return LaunchDescription(actions)
