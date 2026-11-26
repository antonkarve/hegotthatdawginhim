"""
Launch all perception nodes (SPEC_PERCEPTION.md sections 3 and 6.8).

compute:=onboard (default) runs the detector here; compute:=workstation
drops it, starts image_relay and gives lidar_fusion a longer cloud buffer
(the detector then runs in perception_workstation.launch.py).
detector_model:=<dir under models/> overrides model_path.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from lite3_perception.build_info import build_commit

PACKAGE = 'lite3_perception'
# rmw_fastrtps_cpp 6.2.10 (Humble) accepts these; its default is SYNCHRONOUS.
PUBLICATION_MODES = ['ASYNCHRONOUS', 'SYNCHRONOUS', 'AUTO']
# SYNCHRONOUS keeps Humble's default (owner, 2026-11-26): ASYNCHRONOUS is
# opt-in until a robot test shows it reduces lag over Wi-Fi.
PUBLICATION_MODE = 'SYNCHRONOUS'
WORKSTATION_CLOUD_MAX_AGE_S = 2.0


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
    report_before_start = ParameterValue(
        LaunchConfiguration('report_before_start'), value_type=bool)
    arena = ParameterValue(LaunchConfiguration('arena'), value_type=str)
    vlm = {'backend_mode': ParameterValue(LaunchConfiguration('vlm_mode'),
                                          value_type=str),
           'replay_path': ParameterValue(
               LaunchConfiguration('vlm_replay_path'), value_type=str),
           'record_path': ParameterValue(
               LaunchConfiguration('vlm_record_path'), value_type=str)}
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

    def compute_nodes(context):
        compute = LaunchConfiguration('compute').perform(context)
        model = LaunchConfiguration('detector_model').perform(context)
        if compute not in ('onboard', 'workstation'):
            raise ValueError(f"compute must be onboard or workstation, not "
                             f"{compute!r}")
        commit = build_commit(os.path.join(config, 'perception.yaml'))
        print(f'[perception.launch.py] compute {compute}, commit {commit}')
        if compute == 'workstation':
            return [node('image_relay', {'build_commit': commit}),
                    node('lidar_fusion', {
                        'cloud_max_age_s': WORKSTATION_CLOUD_MAX_AGE_S})]
        detector = {'classes_path': os.path.join(config, 'classes.yaml'),
                    'publish_debug_image': publish_debug_image,
                    'build_commit': commit}
        if model:
            detector['model_path'] = model
        return [node('detector', detector), node('lidar_fusion')]

    return LaunchDescription([
        # Fast DDS publishing mode for every node below. ASYNCHRONOUS:
        # publish() returns at once and a per-process thread sends, so a
        # slow Wi-Fi reader (laptop, workstation) cannot stall a callback.
        DeclareLaunchArgument(
            'publication_mode', default_value=PUBLICATION_MODE,
            choices=PUBLICATION_MODES,
            description='RMW_FASTRTPS_PUBLICATION_MODE for these nodes'),
        SetEnvironmentVariable('RMW_FASTRTPS_PUBLICATION_MODE',
                               LaunchConfiguration('publication_mode')),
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
            'vlm_record_path', default_value='',
            description='Live mode: file to append every VLM reply to (a '
                        'replay file for bag tests)'),
        DeclareLaunchArgument(
            'dry_run', default_value='false',
            description='scoring_client validates and logs but sends '
                        'nothing (bag replay, tests, practice runs)'),
        DeclareLaunchArgument(
            'arena', default_value='',
            description='Scoring endpoint: A (left arena facing the '
                        'canteen), B (right), or empty for scoring.arena in '
                        'competition.yaml'),
        DeclareLaunchArgument(
            'report_before_start', default_value='false',
            description='Reporter collects evidence from its start, not '
                        'only after GO (bag replays without a mission '
                        'start; spec 10.10)'),
        DeclareLaunchArgument(
            'publish_debug_image', default_value='true',
            description='Detector publishes annotated images (only while '
                        'subscribed, at debug_image_rate_hz)'),
        DeclareLaunchArgument(
            'competition_path',
            default_value=os.path.join(config, 'competition.yaml'),
            description='Group ID, servers, vocabularies and task targets'),
        DeclareLaunchArgument(
            'compute', default_value='onboard',
            description='onboard: detector on this machine; workstation: '
                        'image_relay here, detector in '
                        'perception_workstation.launch.py (spec 6.8)'),
        DeclareLaunchArgument(
            'detector_model', default_value='',
            description='Model dir under models/ replacing model_path '
                        '(e.g. the INT8 export)'),
        OpaqueFunction(function=compute_nodes),
        node('qr_reader'),
        node('scene_query', {
            **competition, **vlm,
            'prompts_path': os.path.join(config, 'prompts.yaml')}),
        node('reporter', {
            **competition,
            'arena_path': arena_path,
            'publish_fake_report': publish_fake_report,
            'report_before_start': report_before_start}),
        node('scoring_client', {**competition, 'dry_run': dry_run,
                                'arena': arena}),
    ])
