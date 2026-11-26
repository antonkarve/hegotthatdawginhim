"""Start align_node with config/launch_seq.yaml."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context, *args, **kwargs):
    """Build align_node; override image_transport only when it is given."""
    params = [LaunchConfiguration('config').perform(context),
              {'use_sim_time': LaunchConfiguration('use_sim_time')}]
    transport = LaunchConfiguration('image_transport').perform(context)
    # Empty: the config decides. A default here once overrode the config's
    # 'compressed' with 'raw' on the robot (2026-11-26).
    if transport:
        params.append({'image_transport': transport})
    return [Node(package='lite3_launch_seq', executable='align_node',
                 name='align_node', output='screen', parameters=params)]


def generate_launch_description():
    """Launch align_node; config, image_transport and use_sim_time are args."""
    config = os.path.join(get_package_share_directory('lite3_launch_seq'),
                          'config', 'launch_seq.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument(
            'image_transport', default_value='',
            description="'raw' or 'compressed'; empty: from the config"),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_node),
    ])
