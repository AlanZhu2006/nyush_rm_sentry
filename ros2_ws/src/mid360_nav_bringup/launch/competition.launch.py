"""Observe an existing graph, or compose competition navigation and missions.

bridge_max_linear_speed sets the bridge's max_translation_m_s through
navigation_icp.launch.py. The angular limit remains the robot launch default.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _bringup_path(*parts):
    return PathJoinSubstitution([FindPackageShare('mid360_nav_bringup'), *parts])


def _bool(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def _navigation(context):
    source = PythonLaunchDescriptionSource(_bringup_path('launch', 'navigation_icp.launch.py'))
    use_sota = IfCondition(LaunchConfiguration('use_sota_relocalizer')).evaluate(context)

    return [GroupAction([IncludeLaunchDescription(
        source, launch_arguments={
            'match_mode': 'true',
            'max_translation_m_s': LaunchConfiguration('bridge_max_linear_speed'),
            'max_angular_rad_s': LaunchConfiguration('bridge_max_angular_speed'),
            'localization_backend': 'sota' if use_sota else 'legacy',
            'enable_dynamic_tracker': 'false',  # Owned by competition.launch.py below.
            'params_file': LaunchConfiguration('params_file'),
            'map': LaunchConfiguration('map'),
            'pcd_map': LaunchConfiguration('pcd_map'),
            'use_rviz': 'false',  # RViz belongs to the outer launch in both modes.
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )])]


def generate_launch_description():
    navigation = LaunchConfiguration('launch_navigation')
    clock = {'use_sim_time': _bool('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('launch_navigation', default_value='false', choices=['true', 'false'],
                              description='Start navigation and missions. False observes a graph or bag.'),
        DeclareLaunchArgument('enable_decision', default_value='true'),
        DeclareLaunchArgument('enable_nav_dispatch', default_value=navigation,
                              description='Allow Nav2 action goals in mission mode.'),
        DeclareLaunchArgument('enable_dynamic_tracker', default_value='true'),
        DeclareLaunchArgument('bridge_max_linear_speed', default_value='2.5',
                              description='Bridge translation cap in m/s. Use 0.80 for low-speed checks.'),
        DeclareLaunchArgument('bridge_max_angular_speed', default_value='8.0',
                              description='Bridge angular cap in rad/s. Use 2.40 for low-speed checks.'),
        DeclareLaunchArgument('use_sota_relocalizer', default_value='true', choices=['true', 'false'],
                              description='Use sentry_sota_slam BBS+VGICP (default) or legacy direct_icp_probe.'),
        DeclareLaunchArgument('params_file', default_value=_bringup_path(
            'config', 'nav2_params_competition.yaml')),
        DeclareLaunchArgument('map', default_value=_bringup_path('maps', 'arena.yaml')),
        DeclareLaunchArgument('pcd_map', default_value=_bringup_path('maps', 'arena.pcd')),
        DeclareLaunchArgument('zones_file', default_value=PathJoinSubstitution([
            FindPackageShare('sentry_decision'), 'config', 'rmuc_arena_zones.yaml'])),
        DeclareLaunchArgument('arena_profile', default_value='auto',
                              description='auto selects the fixture team. Use rmuc_2025 with a '
                                          'matching 29 x 16 m map and PCD, or local_test indoors.'),
        DeclareLaunchArgument('referee_grace_s', default_value='1.5'),
        DeclareLaunchArgument('nav_action_timeout_s', default_value='3.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        OpaqueFunction(function=_navigation, condition=IfCondition(navigation)),
        Node(package='mid360_nav_bringup', executable='dynamic_obstacle_node', output='screen',
             respawn=True, respawn_delay=1.0,
             parameters=[clock, {
                 'map_path': LaunchConfiguration('pcd_map'),
                 'min_publish_speed': 0.25,
             }],
             condition=IfCondition(LaunchConfiguration('enable_dynamic_tracker'))),
        Node(package='sentry_decision', executable='sentry_decision_node', output='screen',
             respawn=True, respawn_delay=1.0,
             parameters=[clock, {
                 'observer_mode': ParameterValue(EqualsSubstitution(navigation, 'false'),
                                                 value_type=bool),
                 'enable_nav_dispatch': _bool('enable_nav_dispatch'),
                 'arena_profile': LaunchConfiguration('arena_profile'),
                 'zones_file': LaunchConfiguration('zones_file'),
                 'referee_grace_s': ParameterValue(LaunchConfiguration('referee_grace_s'),
                                                  value_type=float),
                 'nav_action_timeout_s': ParameterValue(LaunchConfiguration('nav_action_timeout_s'),
                                                       value_type=float),
             }], condition=IfCondition(LaunchConfiguration('enable_decision'))),
        Node(package='rviz2', executable='rviz2', parameters=[clock],
             arguments=['-d', _bringup_path('rviz', 'nav2_vnc.rviz')],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
