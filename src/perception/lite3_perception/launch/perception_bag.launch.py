"""Launch all perception nodes with use_sim_time for bag replay."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    main_launch = os.path.join(
        get_package_share_directory('lite3_perception'),
        'launch', 'perception.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument(
            'publish_fake_report', default_value='false',
            description='Reporter publishes one fake report (P0 test only)'),
        DeclareLaunchArgument(
            'perception_path',
            default_value=os.path.join(
                get_package_share_directory('lite3_perception'),
                'config', 'perception.yaml'),
            description='Node parameters'),
        DeclareLaunchArgument(
            'cameras_path',
            default_value=os.path.join(
                get_package_share_directory('lite3_perception'),
                'config', 'cameras.yaml'),
            description='Camera topics, transports and rates (e.g. a '
                        'bag-specific copy with compressed side cameras)'),
        DeclareLaunchArgument(
            'vlm_mode', default_value='disabled',
            description='scene_query: disabled by default for replay; '
                        'replay with vlm_replay_path; live only on purpose'),
        DeclareLaunchArgument(
            'vlm_replay_path', default_value='',
            description='Reply file for vlm_mode replay'),
        DeclareLaunchArgument(
            'dry_run', default_value='true',
            description='scoring_client sends nothing (default for replay)'),
        DeclareLaunchArgument(
            'publish_debug_image', default_value='false',
            description='Detector publishes annotated images'),
        DeclareLaunchArgument(
            'competition_path',
            default_value=os.path.join(
                get_package_share_directory('lite3_perception'),
                'config', 'competition.yaml'),
            description='Group ID, servers, vocabularies and task targets'),
        DeclareLaunchArgument(
            'report_before_start', default_value='true',
            description='Collect from the start: the walk bags have no GO'),
        DeclareLaunchArgument('compute', default_value='onboard'),
        DeclareLaunchArgument('vlm_record_path', default_value=''),
        DeclareLaunchArgument('detector_model', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(main_launch),
            launch_arguments={
                'use_sim_time': 'true',
                'publish_fake_report':
                    LaunchConfiguration('publish_fake_report'),
                'competition_path': LaunchConfiguration('competition_path'),
                'publish_debug_image':
                    LaunchConfiguration('publish_debug_image'),
                'cameras_path': LaunchConfiguration('cameras_path'),
                'perception_path': LaunchConfiguration('perception_path'),
                'dry_run': LaunchConfiguration('dry_run'),
                'report_before_start':
                    LaunchConfiguration('report_before_start'),
                'vlm_mode': LaunchConfiguration('vlm_mode'),
                'vlm_replay_path': LaunchConfiguration('vlm_replay_path'),
                'compute': LaunchConfiguration('compute'),
                'vlm_record_path': LaunchConfiguration('vlm_record_path'),
                'detector_model': LaunchConfiguration('detector_model'),
            }.items(),
        ),
    ])
