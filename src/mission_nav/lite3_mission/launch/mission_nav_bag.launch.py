"""Launch all mission_nav nodes with use_sim_time for bag replay."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    main_launch = os.path.join(
        get_package_share_directory('lite3_mission'),
        'launch', 'mission_nav.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(main_launch),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),
    ])
