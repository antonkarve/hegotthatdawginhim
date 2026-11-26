"""
Launch the detector alone on the workstation (SPEC_PERCEPTION.md 6.8).

Pairs with `perception.launch.py compute:=workstation` on the NUC: reads
image_relay's /perception/relay/<camera>/compressed frames, publishes the
usual /perception/detections/<camera>, with the same perception.yaml and
the same commit (checked by image_relay).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from lite3_perception.build_info import build_commit

PACKAGE = 'lite3_perception'
# rmw_fastrtps_cpp 6.2.10 (Humble) accepts these; its default is SYNCHRONOUS.
PUBLICATION_MODES = ['ASYNCHRONOUS', 'SYNCHRONOUS', 'AUTO']
# SYNCHRONOUS keeps Humble's default (owner, 2026-11-26): ASYNCHRONOUS is
# opt-in until a robot test shows it reduces lag over Wi-Fi.
PUBLICATION_MODE = 'SYNCHRONOUS'


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    config = os.path.join(get_package_share_directory(PACKAGE), 'config')

    def detector(context):
        cameras_path = LaunchConfiguration('cameras_path').perform(context)
        perception_path = LaunchConfiguration('perception_path').perform(
            context)
        model = LaunchConfiguration('detector_model').perform(context)
        with open(perception_path) as f:
            prefix = yaml.safe_load(f)['image_relay']['ros__parameters'][
                'relay_topic_prefix']
        with open(cameras_path) as f:
            names = yaml.safe_load(f)['/**']['ros__parameters']['cameras'][
                'names']
        relay = {}
        for name in names:
            relay[f'cameras.{name}.image_topic'] = f'{prefix}/{name}'
            relay[f'cameras.{name}.transport'] = 'compressed'
        commit = build_commit(os.path.join(config, 'perception.yaml'))
        print(f'[perception_workstation.launch.py] commit {commit}')
        extra = {'classes_path': os.path.join(config, 'classes.yaml'),
                 'build_commit': commit,
                 'use_sim_time': ParameterValue(
                     LaunchConfiguration('use_sim_time'), value_type=bool)}
        if model:
            extra['model_path'] = model
        return [Node(package=PACKAGE, executable='detector_node',
                     name='detector', output='screen',
                     parameters=[perception_path, cameras_path, relay,
                                 extra])]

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
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'perception_path',
            default_value=os.path.join(config, 'perception.yaml')),
        DeclareLaunchArgument(
            'cameras_path', default_value=os.path.join(config, 'cameras.yaml'),
            description='The same cameras file as the NUC launch'),
        DeclareLaunchArgument('detector_model', default_value=''),
        OpaqueFunction(function=detector),
    ])
