"""Launch all mission_nav nodes with use_sim_time for bag replay."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    share = get_package_share_directory('lite3_mission')
    main_launch = os.path.join(share, 'launch', 'mission_nav.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument(
            'mission_overrides',
            default_value=os.path.join(share, 'config', 'mission_nav.yaml'),
            description='Extra parameter file for the lite3_mission nodes '
                        '(passed to mission_nav.launch.py)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(main_launch),
            launch_arguments={
                'use_sim_time': 'true',
                'mission_overrides': LaunchConfiguration('mission_overrides'),
            }.items(),
        ),
    ])
