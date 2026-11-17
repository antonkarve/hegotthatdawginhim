"""Launch both side-camera drivers (SPEC_PERCEPTION.md section 5)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from lite3_perception.core.side_cameras import load_side_cameras, node_specs


def _nodes(context: LaunchContext):
    config = load_side_cameras(LaunchConfiguration('config').perform(context))
    overrides = {
        'left': LaunchConfiguration('left_device').perform(context),
        'right': LaunchConfiguration('right_device').perform(context),
    }
    return [
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera',
            namespace=spec.namespace,
            output='screen',
            parameters=[spec.parameters],
        )
        for spec in node_specs(config, overrides)
    ]


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    default_config = os.path.join(
        get_package_share_directory('lite3_perception'),
        'config', 'side_cameras.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='Side-camera driver settings'),
        DeclareLaunchArgument(
            'left_device', default_value='',
            description='Override the left device (e.g. /dev/camera2)'),
        DeclareLaunchArgument(
            'right_device', default_value='',
            description='Override the right device (e.g. /dev/camera1)'),
        OpaqueFunction(function=_nodes),
    ])
