import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction,
                            SetLaunchConfiguration, Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml

_LAUNCH_DIR = str(Path(__file__).resolve().parent)
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)
from lidar_mount import mount_defaults
from mid360_launch import body_to_lidar_arguments, odometry_adapter, primary_lidar_topics


def _configure_nav_params(context, params_file, dual_lidar, bt_xml_path,
                          max_translation_m_s, max_angular_rad_s, map_free_mode=False):
    path = Path(params_file.perform(context)).expanduser()
    try:
        config = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ValueError(f'Cannot read Nav2 parameters {path}: {error}') from error

    if not isinstance(config, dict):
        raise ValueError(f'Invalid Nav2 parameter mapping in {path}')

    bt_params = config.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})
    bt_params['default_nav_to_pose_bt_xml'] = str(bt_xml_path)

    if map_free_mode:
        grid_based = (
            config.setdefault('planner_server', {})
            .setdefault('ros__parameters', {})
            .setdefault('GridBased', {})
        )
        grid_based['allow_unknown'] = True
        # Preserve UNKNOWN pits/unobserved floor in local_costmap so OmniMpcController stops
        # cleanly at unknown ground instead of StaticLayer mapping -1 to FREE (Codex P0-4 + Claude P2-5!).
        local_cm = (
            config.setdefault('local_costmap', {})
            .setdefault('local_costmap', {})
            .setdefault('ros__parameters', {})
        )
        local_cm['track_unknown_space'] = True

    # Keep controller, velocity_smoother, and chassis bridge speed caps strictly synchronized.
    max_lin = float(max_translation_m_s)
    max_ang = float(max_angular_rad_s)
    follow_path = (
        config.get('controller_server', {})
        .get('ros__parameters', {})
        .get('FollowPath', {})
    )
    if isinstance(follow_path, dict):
        if 'max_speed_m_s' in follow_path:
            follow_path['max_speed_m_s'] = min(float(follow_path['max_speed_m_s']), max_lin)
        if 'braking_margin_m' in follow_path and max_lin < 1.5:
            # Keep full 0.20 m / 0.15 m / 0.25 s competition braking margins at high speed;
            # scale down cleanly indoors (<= 0.8 m/s) so tight lab corridors remain navigable
            # without false braking-guard deadlocks.
            indoor_margin = max(0.06, min(float(follow_path['braking_margin_m']), 0.04 + 0.03 * max_lin))
            follow_path['braking_margin_m'] = round(indoor_margin, 3)
            follow_path['proactive_margin_m'] = round(
                max(0.05, min(float(follow_path.get('proactive_margin_m', 0.15)), 0.03 + 0.03 * max_lin)), 3)
            if 'reaction_delay_s' in follow_path:
                # Pipeline latency (sensor + costmap + 50 Hz bridge + swerve) does not shrink
                # arbitrarily with speed cap; keep a physically realistic floor of 0.18 s.
                follow_path['reaction_delay_s'] = round(
                    max(0.18, min(float(follow_path['reaction_delay_s']), 0.18 + 0.04 * max_lin)), 3)
        if 'max_wz_rad_s' in follow_path:
            follow_path['max_wz_rad_s'] = min(float(follow_path['max_wz_rad_s']), max_ang)
        for key in ('vx_max', 'vy_max'):
            if key in follow_path:
                follow_path[key] = min(float(follow_path[key]), max_lin)
        if 'vx_min' in follow_path:
            follow_path['vx_min'] = max(float(follow_path['vx_min']), -max_lin)

    smoother_params = config.get('velocity_smoother', {}).get('ros__parameters', {})
    if isinstance(smoother_params, dict):
        max_vel = smoother_params.get('max_velocity')
        if isinstance(max_vel, list) and len(max_vel) == 3:
            vx = min(float(max_vel[0]), max_lin)
            vy = min(float(max_vel[1]), max_lin)
            wz = min(float(max_vel[2]), max_ang)
            smoother_params['max_velocity'] = [vx, vy, wz]
            smoother_params['min_velocity'] = [-vx, -vy, -wz]

    if dual_lidar:
        observations = {
            'lidar_primary': ('/lidar/points_primary', 'livox_frame'),
            'lidar_secondary': ('/lidar/points_secondary', 'livox_secondary_frame'),
            'lidar_primary_clear': ('/lidar/points_primary_clear', 'livox_frame'),
            'lidar_secondary_clear': ('/lidar/points_secondary_clear', 'livox_secondary_frame'),
        }
        for costmap, layer in [('local_costmap', 'voxel_layer'),
                               ('global_costmap', 'obstacle_layer')]:
            try:
                parameters = config[costmap][costmap]['ros__parameters']
                layer_config = parameters[layer]
            except (KeyError, TypeError) as error:
                raise ValueError(f'{path}: missing Nav2 {costmap}.{layer} parameters') from error

            layer_name = f'{costmap}.{layer}'
            if not isinstance(layer_config, dict):
                raise ValueError(f'{path}: missing Nav2 {layer_name} parameters')
            plugins = parameters.get('plugins')
            if (not isinstance(plugins, list) or layer not in plugins
                    or layer_config.get('enabled') is False):
                raise ValueError(f'{path}: enable {layer_name} for dual LiDAR navigation')
            if not isinstance(layer_config.get('observation_sources'), str):
                raise ValueError(
                    f'{path}: {layer_name} needs a string observation_sources parameter')
            for source, (topic, frame) in observations.items():
                info = layer_config.get(source)
                if (not isinstance(info, dict) or info.get('topic') != topic
                        or info.get('data_type') != 'PointCloud2'
                        or info.get('sensor_frame', '') not in ('', frame)):
                    raise ValueError(
                        f'{path}: {layer_name}.{source} must use {topic} '
                        f'(PointCloud2, frame {frame})')
            layer_config['observation_sources'] = ' '.join(observations)

    rewritten = tempfile.NamedTemporaryFile(
        mode='w', prefix='nyush_nav2_params_', suffix='.yaml', delete=False, encoding='utf-8')
    yaml.safe_dump(config, rewritten, sort_keys=False)
    rewritten.close()
    return rewritten.name


def _icp_cloud_topic(context, dual_lidar, map_free_mode=False):
    if map_free_mode:
        return '/lidar/points_fused' if dual_lidar else '/cloud_registered_body'
    mode = LaunchConfiguration('icp_cloud_mode').perform(context)
    if mode == 'auto':
        pcd_map = Path(LaunchConfiguration('pcd_map').perform(context)).expanduser()
        mode_file = pcd_map.with_suffix('.lidar-mode')
        try:
            mode = mode_file.read_text(encoding='utf-8').strip()
        except FileNotFoundError:
            mode = 'dual' if dual_lidar else 'primary'
        except (OSError, UnicodeError) as error:
            raise ValueError(f'Cannot read LiDAR mode for {pcd_map}: {error}') from error
        if mode not in ('primary', 'single', 'dual'):
            raise ValueError(f'Invalid LiDAR mode {mode!r} in {mode_file}')

    if mode == 'dual':
        if not dual_lidar:
            raise ValueError('icp_cloud_mode:=dual requires a secondary LiDAR mount file')
        return '/lidar/points_fused'
    return '/cloud_registered_body'


def _configure_lidar_topics(context, bt_xml_path, collision_monitor_config):
    dual_lidar = bool(LaunchConfiguration('dual_lidar_mount_file').perform(context))
    map_free_mode = (
        LaunchConfiguration('map_free_mode').perform(context).lower() == 'true'
    )
    use_dual_custom = (
        LaunchConfiguration('use_dual_custom_fastlio').perform(context).lower() == 'true'
    )
    enable_dynamic_tracker = (
        LaunchConfiguration('enable_dynamic_tracker').perform(context).lower() == 'true'
    )
    use_collision_monitor = (
        LaunchConfiguration('use_collision_monitor').perform(context).lower() == 'true'
    )
    use_composition = (
        LaunchConfiguration('use_composition').perform(context).lower() == 'true'
    )
    max_lin = LaunchConfiguration('max_translation_m_s').perform(context)
    max_ang = LaunchConfiguration('max_angular_rad_s').perform(context)
    lidar_topic, imu_topic = primary_lidar_topics(dual_lidar)
    fastlio_lidar_topic = '/lidar/custom_fused' if (dual_lidar and use_dual_custom) else lidar_topic
    icp_cloud_topic = _icp_cloud_topic(context, dual_lidar, map_free_mode)
    params_file = _configure_nav_params(
        context, LaunchConfiguration('params_file'), dual_lidar, bt_xml_path,
        max_lin, max_ang, map_free_mode)
    scan_cloud_topic = '/lidar/points_fused' if dual_lidar else '/cloud_registered_body'
    guard_in_topic = '/cmd_vel_nav_monitored' if use_collision_monitor else '/cmd_vel_nav_smoothed'
    cm_source = 'pointcloud' if dual_lidar else 'scan'

    actions = [
        SetLaunchConfiguration('mid360_dual_lidar', str(dual_lidar).lower()),
        # nav2_bringup/navigation_launch.py evaluates PythonExpression(['not ', use_composition]),
        # which requires Python-capitalized 'True' or 'False'.
        SetLaunchConfiguration('mid360_use_composition_py', 'True' if use_composition else 'False'),
        SetLaunchConfiguration('mid360_primary_lidar_topic', lidar_topic),
        SetLaunchConfiguration('mid360_fastlio_lidar_topic', fastlio_lidar_topic),
        SetLaunchConfiguration('mid360_primary_imu_topic', imu_topic),
        SetLaunchConfiguration('mid360_scan_cloud_topic', scan_cloud_topic),
        SetLaunchConfiguration('mid360_icp_cloud_topic', icp_cloud_topic),
        SetLaunchConfiguration('mid360_nav_params_file', params_file),
        SetLaunchConfiguration('mid360_guard_in_topic', guard_in_topic),
        SetLaunchConfiguration('mid360_sota_map_path', '' if map_free_mode else LaunchConfiguration('pcd_map')),
        SetLaunchConfiguration('mid360_effective_backend', 'sota' if map_free_mode else LaunchConfiguration('localization_backend')),
    ]
    if enable_dynamic_tracker and dual_lidar and not map_free_mode:
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        actions.append(Node(
            package='mid360_nav_bringup',
            executable='dynamic_obstacle_node',
            name='dynamic_obstacle_node',
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=[{
                'use_sim_time': use_sim_time,
                'map_path': LaunchConfiguration('pcd_map'),
                # Ignore stationary moved furniture (already represented at 5 cm in local_costmap)
                # so static chairs do not become giant circular roadblocks in OmniMpcController.
                'min_publish_speed': 0.25,
            }],
        ))
    if map_free_mode:
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        actions.append(Node(
            package='sentry_sota_slam',
            executable='online_traversability_node',
            name='online_traversability_node',
            output='screen',
            parameters=[
                PathJoinSubstitution([FindPackageShare('sentry_sota_slam'), 'config', 'sota_slam.yaml']),
                {
                    'use_sim_time': use_sim_time,
                    'mode': 'map_free',
                    'prior_pcd_path': '',
                    'input_topic': icp_cloud_topic,
                },
            ],
            on_exit=Shutdown(reason='online traversability mapper exited'),
        ))
    if use_collision_monitor:
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        actions.append(Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[
                str(collision_monitor_config),
                {
                    'use_sim_time': use_sim_time,
                    'observation_sources': [cm_source],
                },
            ],
            on_exit=Shutdown(reason='collision_monitor exited'),
        ))
        actions.append(Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_collision_monitor',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
                'node_names': ['collision_monitor'],
            }],
        ))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('mid360_nav_bringup'))
    fast_lio_share = Path(get_package_share_directory('fast_lio'))
    nav2_share = Path(get_package_share_directory('nav2_bringup'))

    robot_args = {
        name: LaunchConfiguration(name) for name in (
            'use_sim_time', 'chassis_port', 'livox_config', 'dual_lidar_mount_file',
            'wheel_odom_topic', 'max_translation_m_s', 'max_angular_rad_s',
            'base_length', 'base_width', 'base_height',
            'lidar_x', 'lidar_y', 'lidar_z', 'lidar_roll', 'lidar_pitch',
            'lidar_yaw')
    }
    robot_args.update({
        'use_ekf': 'false',
        'xfer_format': '1',
        'use_scan': 'false',
        'dual_lidar_fixed_frame': 'odom',
        'allow_single_lidar_fallback': LaunchConfiguration('match_mode'),
        'navigation_command_topic': '/cmd_vel_nav_ready',
    })

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('chassis_port', default_value=''),
        DeclareLaunchArgument(
            'livox_config',
            default_value=str(share / 'config' / 'mid360_config.json')),
        DeclareLaunchArgument(
            'dual_lidar_mount_file',
            default_value=str(share / 'config' / 'secondary_mount_candidate.yaml'),
            description='Secondary MID-360 mount YAML. Empty uses single LiDAR.'),
        DeclareLaunchArgument(
            'fastlio_config',
            default_value=str(fast_lio_share / 'config' / 'mid360.yaml')),
        DeclareLaunchArgument('wheel_odom_topic', default_value='/wheel/odom'),
        DeclareLaunchArgument('max_translation_m_s', default_value='0.80'),
        DeclareLaunchArgument('max_angular_rad_s', default_value='2.40'),
        DeclareLaunchArgument(
            'localization_backend', default_value='sota', choices=['sota', 'legacy'],
            description='Localization backend: sota (sentry_sota_slam BBS+VGICP, default) or legacy (direct_icp_probe).'),
        DeclareLaunchArgument(
            'map_free_mode', default_value='false', choices=['true', 'false'],
            description='Simultaneous online 2.5D mapping + navigation without a prior map.'),
        DeclareLaunchArgument(
            'use_dual_custom_fastlio', default_value='true', choices=['true', 'false'],
            description='Feed non-overlapping dual-MID-360 /lidar/custom_fused into FAST-LIO2 when dual LiDAR is enabled.'),
        DeclareLaunchArgument(
            'enable_dynamic_tracker', default_value='true', choices=['true', 'false'],
            description='Run static-map subtraction + Kalman MOT (/perception/dynamic_obstacles) in prior-map mode.'),
        DeclareLaunchArgument(
            'map', default_value=str(share / 'maps' / 'arena.yaml')),
        DeclareLaunchArgument(
            'pcd_map', default_value=str(share / 'maps' / 'arena.pcd')),
        DeclareLaunchArgument(
            'icp_cloud_mode', default_value='auto', choices=['auto', 'primary', 'dual'],
            description='Auto uses /lidar/points_fused when dual LiDAR is enabled.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=str(share / 'config' / 'nav2_params_competition.yaml')),
        DeclareLaunchArgument(
            'icp_params_file',
            default_value=str(share / 'config' / 'icp_localization.yaml')),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'use_composition', default_value='true',
            description='Run Nav2 servers inside one rclcpp component container.'),
        DeclareLaunchArgument(
            'use_collision_monitor', default_value='true',
            description='Enable nav2_collision_monitor polygon stop/slowdown guard.'),
        DeclareLaunchArgument(
            'match_mode', default_value='false',
            description='Enable competition resilience (primary-only fallback on secondary dropout).'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'rviz_config', default_value=str(share / 'rviz' / 'nav2_vnc.rviz')),
        DeclareLaunchArgument('base_length', default_value='0.55'),
        DeclareLaunchArgument('base_width', default_value='0.55'),
        DeclareLaunchArgument('base_height', default_value='0.50'),
        *(DeclareLaunchArgument(name, default_value=value)
          for name, value in mount_defaults().items()),
        *body_to_lidar_arguments(),
        DeclareLaunchArgument('icp_auto_start', default_value='true'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_z', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('fitness_threshold', default_value='0.10'),
        DeclareLaunchArgument('xy_search_steps', default_value='3'),
        DeclareLaunchArgument('yaw_offset_deg', default_value='180.0'),

        OpaqueFunction(
            function=_configure_lidar_topics,
            args=[
                share / 'config' / 'sentry_nav_to_pose_bt.xml',
                share / 'config' / 'collision_monitor.yaml',
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / 'launch' / 'robot.launch.py')),
            launch_arguments=robot_args.items(),
        ),
        Node(
            package='fast_lio',
            executable='fastlio_mapping',
            name='laser_mapping',
            output='screen',
            parameters=[
                LaunchConfiguration('fastlio_config'),
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                    'common.lid_topic': LaunchConfiguration('mid360_fastlio_lidar_topic'),
                    'common.imu_topic': LaunchConfiguration('mid360_primary_imu_topic'),
                    'preprocess.lidar_type': 1,
                    'preprocess.timestamp_unit': 3,
                    'mapping.extrinsic_est_en': False,
                    'publish.path_en': False,
                    'publish.map_en': False,
                    'pcd_save.pcd_save_en': False,
                },
            ],
            # The upstream FAST-LIO build publishes camera_init->body. The
            # adapter below publishes the authoritative odom->base_link TF.
            remappings=[('/tf', '/fastlio/tf_internal')],
            on_exit=Shutdown(reason='FAST-LIO exited; no odometry fallback'),
        ),
        odometry_adapter('odom'),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=[
                str(share / 'config' / 'pointcloud_to_laserscan.yaml'),
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                },
            ],
            remappings=[
                ('cloud_in', LaunchConfiguration('mid360_scan_cloud_topic')),
                ('scan', '/scan'),
            ],
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('map_free_mode')),
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                    'yaml_filename': LaunchConfiguration('map'),
                },
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_icp_localization',
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('map_free_mode')),
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'autostart': ParameterValue(
                    LaunchConfiguration('autostart'), value_type=bool),
                'node_names': ['map_server'],
            }],
        ),
        Node(
            package='icp_probe',
            executable='direct_icp_probe',
            name='direct_icp_probe',
            output='screen',
            condition=IfCondition(EqualsSubstitution(
                LaunchConfiguration('mid360_effective_backend'), 'legacy')),
            parameters=[
                LaunchConfiguration('icp_params_file'),
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                    'map_path': LaunchConfiguration('pcd_map'),
                    'input_topic': LaunchConfiguration('mid360_icp_cloud_topic'),
                    'auto_start': ParameterValue(
                        LaunchConfiguration('icp_auto_start'), value_type=bool),
                    'initial_x': ParameterValue(
                        LaunchConfiguration('initial_x'), value_type=float),
                    'initial_y': ParameterValue(
                        LaunchConfiguration('initial_y'), value_type=float),
                    'initial_z': ParameterValue(
                        LaunchConfiguration('initial_z'), value_type=float),
                    'initial_yaw': ParameterValue(
                        LaunchConfiguration('initial_yaw'), value_type=float),
                    'fitness_threshold': ParameterValue(
                        LaunchConfiguration('fitness_threshold'), value_type=float),
                    'xy_search_steps': ParameterValue(
                        LaunchConfiguration('xy_search_steps'), value_type=int),
                    'yaw_offset_deg': ParameterValue(
                        LaunchConfiguration('yaw_offset_deg'), value_type=float),
                },
            ],
            on_exit=Shutdown(reason='ICP localization exited'),
        ),
        Node(
            package='sentry_sota_slam',
            executable='sota_relocalizer_node',
            name='sota_relocalizer_node',
            output='screen',
            condition=IfCondition(EqualsSubstitution(
                LaunchConfiguration('mid360_effective_backend'), 'sota')),
            parameters=[
                PathJoinSubstitution([FindPackageShare('sentry_sota_slam'), 'config', 'sota_slam.yaml']),
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                    'map_path': LaunchConfiguration('mid360_sota_map_path'),
                    'input_topic': LaunchConfiguration('mid360_icp_cloud_topic'),
                    'auto_start': ParameterValue(
                        LaunchConfiguration('icp_auto_start'), value_type=bool),
                },
            ],
            on_exit=Shutdown(reason='SOTA relocalizer exited'),
        ),
        Node(
            package='mid360_nav_bringup',
            executable='navigation_guard.py',
            name='navigation_guard',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'require_dual_lidar': ParameterValue(
                    LaunchConfiguration('mid360_dual_lidar'), value_type=bool),
                'allow_single_lidar_fallback': ParameterValue(
                    LaunchConfiguration('match_mode'), value_type=bool),
                'cmd_vel_in_topic': LaunchConfiguration('mid360_guard_in_topic'),
            }],
            on_exit=Shutdown(reason='navigation command guard exited'),
        ),
        GroupAction([
            SetRemap(src='/cmd_vel', dst='/cmd_vel_nav'),
            SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_nav_smoothed'),
            Node(
                condition=IfCondition(LaunchConfiguration('use_composition')),
                name='nav2_container',
                package='rclcpp_components',
                executable='component_container_isolated',
                parameters=[
                    LaunchConfiguration('mid360_nav_params_file'),
                    {'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool)},
                ],
                output='screen',
                on_exit=Shutdown(reason='Nav2 component container exited'),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav2_share / 'launch' / 'navigation_launch.py')),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'params_file': LaunchConfiguration('mid360_nav_params_file'),
                    'autostart': LaunchConfiguration('autostart'),
                    'use_composition': LaunchConfiguration('mid360_use_composition_py'),
                    'container_name': 'nav2_container',
                }.items(),
            ),
        ]),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            output='screen',
            # Xtigervnc uses CPU-based llvmpipe rendering. Keep visualization
            # below the priority of FAST-LIO and Nav2 control callbacks.
            prefix=['nice -n 10'],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            on_exit=Shutdown(reason='rviz exited'),
        ),
    ])
