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
    config = os.path.join(share, 'config')
    arena_path = os.path.join(
        get_package_share_directory('lite3_bringup'), 'config', 'arena.yaml')

    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)
    publish_fake_report = ParameterValue(
        LaunchConfiguration('publish_fake_report'), value_type=bool)
    publish_debug_image = ParameterValue(
        LaunchConfiguration('publish_debug_image'), value_type=bool)
    dry_run = ParameterValue(LaunchConfiguration('dry_run'), value_type=bool)
    vlm = {'backend_mode': ParameterValue(LaunchConfiguration('vlm_mode'),
                                          value_type=str),
           'replay_path': ParameterValue(
               LaunchConfiguration('vlm_replay_path'), value_type=str)}
    competition = {'competition_path': ParameterValue(
        LaunchConfiguration('competition_path'), value_type=str)}

    common = [
        LaunchConfiguration('perception_path'),
        LaunchConfiguration('cameras_path'),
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
        DeclareLaunchArgument(
            'perception_path',
            default_value=os.path.join(config, 'perception.yaml'),
            description='Node parameters (e.g. a copy with other detector '
                        'threads or model)'),
        DeclareLaunchArgument(
            'cameras_path',
            default_value=os.path.join(config, 'cameras.yaml'),
            description='Camera topics, transports and rates'),
        DeclareLaunchArgument(
            'vlm_mode', default_value='live',
            description='scene_query backends: live, replay (bag tests, '
                        'with vlm_replay_path) or disabled (nothing sent)'),
        DeclareLaunchArgument(
            'vlm_replay_path', default_value='',
            description='Reply file for vlm_mode replay'),
        DeclareLaunchArgument(
            'dry_run', default_value='false',
            description='scoring_client validates and logs but sends '
                        'nothing (bag replay, tests, practice runs)'),
        DeclareLaunchArgument(
            'publish_debug_image', default_value='false',
            description='Detector publishes annotated images'),
        DeclareLaunchArgument(
            'competition_path',
            default_value=os.path.join(config, 'competition.yaml'),
            description='Group ID, servers, vocabularies and task targets'),
        node('detector', {
            'classes_path': os.path.join(config, 'classes.yaml'),
            'publish_debug_image': publish_debug_image}),
        node('lidar_fusion'),
        node('qr_reader'),
        node('scene_query', {
            **competition, **vlm,
            'prompts_path': os.path.join(config, 'prompts.yaml')}),
        node('reporter', {
            **competition,
            'arena_path': arena_path,
            'publish_fake_report': publish_fake_report}),
        node('scoring_client', {**competition, 'dry_run': dry_run}),
    ])
