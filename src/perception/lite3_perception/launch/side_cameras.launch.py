"""Launch both side-camera drivers and their static frames (spec 5; SPEC 6.3)."""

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
    share = get_package_share_directory('lite3_perception')
    default_config = os.path.join(share, 'config', 'side_cameras.yaml')
    default_extrinsics = os.path.join(share, 'config', 'calibration',
                                      'extrinsics.yaml')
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
        DeclareLaunchArgument(
            'extrinsics', default_value=default_extrinsics,
            description='Side-camera mounts (docs/SPEC.md 6.3)'),
        OpaqueFunction(function=_nodes),
        Node(
            package='lite3_perception',
            executable='static_frames_node',
            name='static_frames',
            output='screen',
            parameters=[{'extrinsics_path': LaunchConfiguration('extrinsics')}],
        ),
    ])
