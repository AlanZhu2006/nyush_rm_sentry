import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_LAUNCH_DIR = str(Path(__file__).resolve().parent)
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)
from lidar_mount import mount_defaults


def generate_launch_description():
    share = Path(get_package_share_directory('mid360_nav_bringup'))
    sensors_launch = share / 'launch' / 'sensors.launch.py'

    forwarded_sensor_args = {
        name: LaunchConfiguration(name) for name in (
            'use_sim_time', 'livox_config', 'xfer_format', 'use_scan',
            'scan_cloud_topic', 'dual_lidar_mount_file', 'dual_lidar_fixed_frame',
            'allow_single_lidar_fallback',
            'base_length', 'base_width',
            'base_height', 'lidar_x', 'lidar_y', 'lidar_z', 'lidar_roll',
            'lidar_pitch', 'lidar_yaw')
    }

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('chassis_port', default_value=''),
        DeclareLaunchArgument('livox_config', default_value=str(share / 'config' / 'mid360_config.json')),
        DeclareLaunchArgument('xfer_format', default_value='0'),
        DeclareLaunchArgument('use_scan', default_value='true'),
        DeclareLaunchArgument('scan_cloud_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('dual_lidar_mount_file', default_value=''),
        DeclareLaunchArgument('dual_lidar_fixed_frame', default_value=''),
        DeclareLaunchArgument('allow_single_lidar_fallback', default_value='false'),
        DeclareLaunchArgument('wheel_odom_topic', default_value='/wheel/odom'),
        DeclareLaunchArgument(
            'navigation_command_topic', default_value='/cmd_vel_nav_smoothed'),
        DeclareLaunchArgument('max_translation_m_s', default_value='0.80'),
        DeclareLaunchArgument('max_angular_rad_s', default_value='2.40'),
        DeclareLaunchArgument('base_length', default_value='0.55'),
        DeclareLaunchArgument('base_width', default_value='0.55'),
        DeclareLaunchArgument('base_height', default_value='0.50'),
        *(DeclareLaunchArgument(name, default_value=value)
          for name, value in mount_defaults().items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sensors_launch)),
            launch_arguments=forwarded_sensor_args.items(),
        ),
        Node(
            package='mid360_nav_bringup',
            executable='sentry_nav2_bridge.py',
            name='sentry_nav2_bridge',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('chassis_port'),
                'command_topic': '/cmd_vel',
                'odom_topic': LaunchConfiguration('wheel_odom_topic'),
                'command_rate_hz': 50.0,
                'max_translation_m_s': ParameterValue(
                    LaunchConfiguration('max_translation_m_s'), value_type=float),
                'max_angular_rad_s': ParameterValue(
                    LaunchConfiguration('max_angular_rad_s'), value_type=float),
            }],
            on_exit=Shutdown(
                reason='chassis bridge exited; no wheel odometry feedback'),
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_ekf')),
            parameters=[str(share / 'config' / 'ekf.yaml'),
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            remappings=[
                ('/wheel/odom', LaunchConfiguration('wheel_odom_topic')),
                ('odometry/filtered', '/odom'),
            ],
        ),
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[
                str(share / 'config' / 'twist_mux.yaml'),
                {'topics.navigation.topic': LaunchConfiguration('navigation_command_topic')},
            ],
            remappings=[('cmd_vel_out', '/cmd_vel')],
        ),
    ])
