"""Launch both side-camera drivers and their static frames (spec 5; SPEC 6.3)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from lite3_perception.core.side_cameras import load_side_cameras, node_specs


def _nodes(context: LaunchContext):
    path = LaunchConfiguration('config').perform(context)
    left = LaunchConfiguration('left_device').perform(context)
    right = LaunchConfiguration('right_device').perform(context)
    supervise = LaunchConfiguration('supervise').perform(context)
    drivers = context.launch_configurations.get('drivers', 'true').lower()
    if drivers in ('false', '0'):
        # Frames only: no drivers (side cameras missing, bringup.sh
        # --no-side-cameras); the reporter still needs their frames.
        return []
    if drivers not in ('true', '1'):
        raise ValueError(f'drivers must be true or false, got {drivers}')
    if supervise.lower() in ('true', '1'):
        # The supervisor starts the drivers itself and restarts a silent one.
        return [Node(
            package='lite3_perception',
            executable='side_camera_supervisor_node',
            name='side_camera_supervisor',
            output='screen',
            parameters=[
                LaunchConfiguration('supervisor_config').perform(context),
                {'side_cameras_path': path, 'left_device': left,
                 'right_device': right}],
        )]
    if supervise.lower() not in ('false', '0'):
        raise ValueError(f'supervise must be true or false, got {supervise}')
    config = load_side_cameras(path)
    return [
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera',
            namespace=spec.namespace,
            output='screen',
            parameters=[spec.parameters],
        )
        for spec in node_specs(config, {'left': left, 'right': right})
    ]


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    share = get_package_share_directory('lite3_perception')
    default_config = os.path.join(share, 'config', 'side_cameras.yaml')
    default_supervisor = os.path.join(share, 'config',
                                      'side_camera_supervisor.yaml')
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
            'drivers', default_value='true',
            description='Start the camera drivers; false publishes only '
                        'the side-camera frames (cameras missing)'),
        DeclareLaunchArgument(
            'supervise', default_value='true',
            description='Run the drivers under the supervisor, which '
                        'restarts a driver whose frames stop; false '
                        'launches them directly'),
        DeclareLaunchArgument(
            'supervisor_config', default_value=default_supervisor,
            description='Supervisor settings'),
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
