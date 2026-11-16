"""Launch all perception nodes (SPEC_PERCEPTION.md section 3)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'lite3_perception'


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    share = get_package_share_directory(PACKAGE)
    bringup_share = get_package_share_directory('lite3_bringup')
    config = os.path.join(share, 'config')
    mission_path = os.path.join(bringup_share, 'config', 'mission.yaml')

    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)
    publish_fake_report = ParameterValue(
        LaunchConfiguration('publish_fake_report'), value_type=bool)

    common = [
        os.path.join(config, 'perception.yaml'),
        os.path.join(config, 'cameras.yaml'),
        {'use_sim_time': use_sim_time},
    ]

    def node(name: str, extra: dict = None) -> Node:
        return Node(
            package=PACKAGE,
            executable=f'{name}_node',
            name=name,
            output='screen',
            parameters=common + ([extra] if extra else []),
        )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (bag replay)'),
        DeclareLaunchArgument(
            'publish_fake_report', default_value='false',
            description='Reporter publishes one fake report (P0 test only)'),
        node('detector', {
            'classes_path': os.path.join(config, 'classes.yaml')}),
        node('lidar_fusion'),
        node('qr_reader'),
        node('scene_query', {
            'competition_path': os.path.join(config, 'competition.yaml'),
            'prompts_path': os.path.join(config, 'prompts.yaml')}),
        node('reporter', {
            'mission_path': mission_path,
            'publish_fake_report': publish_fake_report}),
    ])
