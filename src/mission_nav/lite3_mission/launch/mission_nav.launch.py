"""Launch all mission_nav nodes, each with its package's config."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

# (package, executable, config file in that package's config/)
NODES = [
    ('lite3_mission', 'mission_control_node', 'mission_nav.yaml'),
    ('lite3_mission', 'exploration_node', 'mission_nav.yaml'),
    ('lite3_mission', 'stairs_registry_node', 'mission_nav.yaml'),
    ('lite3_mission', 'odom_bridge_node', 'mission_nav.yaml'),
    ('lite3_locomotion', 'locomotion_manager_node', 'locomotion.yaml'),
    ('lite3_locomotion', 'stairs_behaviour_node', 'locomotion.yaml'),
    ('lite3_locomotion', 'curtain_behaviour_node', 'locomotion.yaml'),
    ('lite3_mission', 'arena_frame_node', 'mission_nav.yaml'),
]

# Nav2 nodes (package, executable, node name), all from config/nav2.yaml.
NAV2_NODES = [
    ('nav2_controller', 'controller_server', 'controller_server'),
    ('nav2_planner', 'planner_server', 'planner_server'),
    ('nav2_behaviors', 'behavior_server', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
    ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother'),
    ('nav2_map_server', 'costmap_filter_info_server',
     'costmap_filter_info_server'),
    ('nav2_lifecycle_manager', 'lifecycle_manager',
     'lifecycle_manager_navigation'),
]
NAV2_REMAPPED = {'controller_server', 'behavior_server', 'velocity_smoother'}


def _config(package: str, name: str) -> str:
    return os.path.join(get_package_share_directory(package), 'config', name)


def _remappings(node: str) -> list:
    with open(_config('lite3_mission', 'remappings.yaml')) as f:
        return list(yaml.safe_load(f)[node].items())


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    with_slam = IfCondition(LaunchConfiguration('slam'))
    sim_time = {'use_sim_time': use_sim_time}
    actions = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (true for bag replay)'),
        DeclareLaunchArgument(
            'robot_output', default_value='false',
            description='Let locomotion_manager command the real robot, '
                        'with the 2 Hz heartbeat it needs (owner only, '
                        'HUMAN tests; P2-D1)'),
        DeclareLaunchArgument(
            'stairs_gait', default_value='true',
            description='Allow the stairs gait (enter AI, AI basic gait) '
                        'under the cell rule; false keeps the robot out of '
                        'the AI state, so a stairs crossing is refused'),
        DeclareLaunchArgument(
            'hi_step_run', default_value='false',
            description='Walk the whole run in the terrain gait (RUG high '
                        'step), except the stairs (AI gait); mission '
                        'control terrain_gait_whole_run'),
        DeclareLaunchArgument(
            'ai_state_file', default_value='',
            description='File in which locomotion_manager keeps the AI '
                        'state as last commanded, so that a restart after '
                        'a stairs abort still sends exit AI before the '
                        'normal gait (run_robot.sh sets it; empty: not '
                        'kept)'),
        DeclareLaunchArgument(
            'locomotion_overrides',
            default_value=_config('lite3_locomotion', 'locomotion.yaml'),
            description='Extra parameter file for locomotion_manager, '
                        'applied after locomotion.yaml (HUMAN-test settings '
                        'such as send_moving_mode); cannot enable robot output'),
        DeclareLaunchArgument(
            'mission_overrides',
            default_value=_config('lite3_mission', 'mission_nav.yaml'),
            description='Extra parameter file for the lite3_mission nodes, '
                        'applied after mission_nav.yaml (e.g. final_cell per '
                        'arena)'),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Start slam_toolbox'),
        DeclareLaunchArgument(
            'slice', default_value='true',
            description='Start the height slice (false: something else '
                        'publishes /mission_nav/scan, e.g. the P3 simulation)'),
        DeclareLaunchArgument(
            'nav2', default_value='true',
            description='Start Nav2 (planner, controller, behaviours, '
                        'velocity smoother, lifecycle manager)'),
    ]
    arena_yaml = {'arena_yaml_path': os.path.join(
        get_package_share_directory('lite3_bringup'), 'config', 'arena.yaml')}
    robot_output = {'robot_output_enabled': ParameterValue(
        LaunchConfiguration('robot_output'), value_type=bool)}
    # The robot obeys velocity commands only while the 2 Hz heartbeat runs
    # (P2 G3, 2026-11-20), so robot output always brings the heartbeat with
    # it (owner decision E3, 2026-11-23).
    heartbeat = {'heartbeat_enabled': ParameterValue(
        LaunchConfiguration('robot_output'), value_type=bool)}
    stairs_gait = {'stairs_gait_enabled': ParameterValue(
        LaunchConfiguration('stairs_gait'), value_type=bool)}
    ai_state = {'ai_state_file': ParameterValue(
        LaunchConfiguration('ai_state_file'), value_type=str)}
    hi_step_run = {'terrain_gait_whole_run': ParameterValue(
        LaunchConfiguration('hi_step_run'), value_type=bool)}
    for package, executable, config in NODES:
        # robot_output comes last so an override file cannot enable output,
        # nor run output without the heartbeat.
        extra = [LaunchConfiguration('locomotion_overrides'), robot_output,
                 heartbeat, stairs_gait, ai_state] \
            if executable == 'locomotion_manager_node' else []
        if package == 'lite3_mission':
            extra = [LaunchConfiguration('mission_overrides')]
        if executable in ('exploration_node', 'mission_control_node',
                          'arena_frame_node', 'stairs_registry_node'):
            extra.append(arena_yaml)
        if executable == 'mission_control_node':
            extra.append(hi_step_run)
        actions.append(Node(
            package=package,
            executable=executable,
            parameters=[_config(package, config), sim_time] + extra,
            output='screen',
        ))
    actions.append(Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        parameters=[_config('lite3_locomotion', 'twist_mux.yaml'), sim_time],
        remappings=_remappings('twist_mux'),
        output='screen',
    ))
    actions.append(Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        parameters=[_config('lite3_mission', 'slice.yaml'), sim_time],
        remappings=_remappings('pointcloud_to_laserscan'),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('slam'), "' == 'true' and '",
            LaunchConfiguration('slice'), "' == 'true'"])),
        output='screen',
    ))
    actions.append(Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[_config('lite3_mission', 'slam.yaml'), sim_time],
        condition=with_slam,
        output='screen',
    ))
    nav2_params = [_config('lite3_mission', 'nav2.yaml'), sim_time,
                   {'default_nav_to_pose_bt_xml':
                    _config('lite3_mission', 'navigate_to_pose.xml'),
                    # Unused (one goal at a time); the default tree needs
                    # the spin behaviour, which is not loaded.
                    'default_nav_through_poses_bt_xml':
                    _config('lite3_mission', 'navigate_to_pose.xml')}]
    with_nav2 = IfCondition(LaunchConfiguration('nav2'))
    for package, executable, name in NAV2_NODES:
        actions.append(Node(
            package=package,
            executable=executable,
            name=name,
            parameters=nav2_params,
            remappings=_remappings(name) if name in NAV2_REMAPPED else [],
            condition=with_nav2,
            output='screen',
        ))
    # Test runs with the shared-memory-only DDS profile (src/mission_nav/
    # CLAUDE.md): nodes started at the same instant collide on a Fast DDS
    # port file and cannot be heard. LITE3_START_STAGGER_S starts them that
    # many seconds apart. Unset (the robot): started together, as before.
    stagger = float(os.environ.get('LITE3_START_STAGGER_S', '') or 0.0)
    if stagger > 0.0:
        nodes = [a for a in actions if isinstance(a, Node)]
        actions = [a for a in actions if not isinstance(a, Node)] + [
            TimerAction(period=k * stagger, actions=[node])
            for k, node in enumerate(nodes)]
    return LaunchDescription(actions)
