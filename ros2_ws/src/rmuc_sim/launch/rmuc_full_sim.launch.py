"""Full-stack RMUC 2025 3D simulation launching our exact calibrated NYUSH sentry stack."""

import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("mid360_nav_bringup"))
    fast_lio_share = Path(get_package_share_directory("fast_lio"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    sota_share = Path(get_package_share_directory("sentry_sota_slam"))

    bringup_launch_dir = str(bringup_share / "launch")
    if bringup_launch_dir not in sys.path:
        sys.path.insert(0, bringup_launch_dir)
    from lidar_mount import mount_defaults
    from mid360_launch import body_to_lidar_arguments, odometry_adapter

    urdf_path = bringup_share / "urdf" / "robot.urdf.xacro"
    mounts = mount_defaults()

    robot_description = ParameterValue(
        Command([
            "xacro", " ", str(urdf_path),
            " base_length:=0.55 base_width:=0.55 base_height:=0.50",
            f" lidar_x:={mounts['lidar_x']} lidar_y:={mounts['lidar_y']} lidar_z:={mounts['lidar_z']}",
            f" lidar_roll:={mounts['lidar_roll']} lidar_pitch:={mounts['lidar_pitch']} lidar_yaw:={mounts['lidar_yaw']}",
            " use_secondary_lidar:=true",
            f" secondary_lidar_x:=-0.0185 secondary_lidar_y:=0.1781 secondary_lidar_z:=0.4031",
            f" secondary_lidar_roll:=0.02159 secondary_lidar_pitch:=1.02640 secondary_lidar_yaw:=1.63640",
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("mid360_primary_imu_topic", default_value="/livox/imu_192_168_1_182"),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in mounts.items()],
        *body_to_lidar_arguments(),
        DeclareLaunchArgument(
            "stl_path",
            default_value="/home/nyush/robot_ws/sim_assets/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2025/meshes/rmuc_2025.stl",
        ),
        DeclareLaunchArgument(
            "pcd_map",
            default_value="/home/nyush/robot_ws/sim_assets/rmuc_2025_arena.pcd",
        ),
        DeclareLaunchArgument(
            "map_yaml",
            default_value="/home/nyush/robot_ws/sim_assets/rmuc_2025_arena.yaml",
        ),
        DeclareLaunchArgument("spawn_x", default_value="3.4"),
        DeclareLaunchArgument("spawn_y", default_value="9.5"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument("map_free_mode", default_value="false"),
        DeclareLaunchArgument("use_dual_custom_fastlio", default_value="false"),
        DeclareLaunchArgument("nav2_params", default_value=str(bringup_share / "config" / "nav2_params.yaml")),
        DeclareLaunchArgument("enable_nav2", default_value="true"),
        DeclareLaunchArgument("enable_dynamic_tracker", default_value="false"),
        DeclareLaunchArgument("enable_decision", default_value="false"),

        # 1. Exact NYUSH robot URDF + static TF tree (including both calibrated tilted MID-360s)
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="secondary_lidar_tf",
            output="screen",
            arguments=[
                "--x", "-0.0185", "--y", "0.1781", "--z", "0.4031",
                "--roll", "0.02159", "--pitch", "1.02640", "--yaw", "1.63640",
                "--frame-id", "base_link", "--child-frame-id", "livox_secondary_frame",
            ],
        ),

        # 2. Official RMUC 2025 3D BVH Digital-Twin Simulator
        Node(
            package="rmuc_sim",
            executable="rmuc_sentry_sim_node",
            name="rmuc_sentry_sim_node",
            output="screen",
            parameters=[{
                "stl_path": LaunchConfiguration("stl_path"),
                "spawn_x": ParameterValue(LaunchConfiguration("spawn_x"), value_type=float),
                "spawn_y": ParameterValue(LaunchConfiguration("spawn_y"), value_type=float),
                "spawn_yaw": ParameterValue(LaunchConfiguration("spawn_yaw"), value_type=float),
                "rays_per_lidar": 6000,
                "enable_moving_robots": True,
            }],
        ),

        # 3. Dual MID-360 Fusion + Patchwork++ 3D Ground Segmentation + /lidar/custom_fused
        Node(
            package="mid360_nav_bringup",
            executable="dual_mid360_fusion",
            name="dual_mid360_fusion",
            output="screen",
            parameters=[{
                "primary_topic": "/livox/lidar_192_168_1_182",
                "secondary_topic": "/livox/lidar_192_168_1_3",
                "imu_topic": "/livox/imu_192_168_1_182",
                "fixed_frame": "odom",
                "allow_single_lidar_fallback": True,
            }],
        ),

        # 4. Real FAST-LIO2 consuming live simulated primary or dual /lidar/custom_fused + 200 Hz tilted IMU
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="laser_mapping",
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("use_dual_custom_fastlio")),
            parameters=[
                str(fast_lio_share / "config" / "mid360.yaml"),
                {
                    "common.lid_topic": "/livox/lidar_192_168_1_182",
                    "common.imu_topic": "/livox/imu_192_168_1_182",
                    "preprocess.lidar_type": 1,
                    "preprocess.timestamp_unit": 3,
                    "mapping.extrinsic_est_en": False,
                    "publish.path_en": False,
                    "publish.map_en": False,
                    "pcd_save.pcd_save_en": False,
                },
            ],
            remappings=[("/tf", "/fastlio/tf_internal")],
        ),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="laser_mapping",
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_dual_custom_fastlio")),
            parameters=[
                str(fast_lio_share / "config" / "mid360.yaml"),
                {
                    "common.lid_topic": "/lidar/custom_fused",
                    "common.imu_topic": "/livox/imu_192_168_1_182",
                    "preprocess.lidar_type": 1,
                    "preprocess.timestamp_unit": 3,
                    "mapping.extrinsic_est_en": False,
                    "publish.path_en": False,
                    "publish.map_en": False,
                    "pcd_save.pcd_save_en": False,
                },
            ],
            remappings=[("/tf", "/fastlio/tf_internal")],
        ),
        odometry_adapter("odom"),

        # 5. PointCloud -> LaserScan for Nav2 / collision_monitor
        Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            output="screen",
            parameters=[str(bringup_share / "config" / "pointcloud_to_laserscan.yaml")],
            remappings=[("cloud_in", "/lidar/points_fused"), ("scan", "/scan")],
        ),

        # 6A. Prior-map SOTA 10 Hz VGICP + BBS Relocalizer (when map_free_mode:=false)
        Node(
            package="sentry_sota_slam",
            executable="sota_relocalizer_node",
            name="sota_relocalizer_node",
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("map_free_mode")),
            parameters=[
                str(sota_share / "config" / "sota_slam.yaml"),
                {
                    "map_path": LaunchConfiguration("pcd_map"),
                    "use_referee_start_zone": True,
                    "red_start_x": ParameterValue(LaunchConfiguration("spawn_x"), value_type=float),
                    "red_start_y": ParameterValue(LaunchConfiguration("spawn_y"), value_type=float),
                    "team_roi_radius": 5.0,
                },
            ],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("map_free_mode")),
            parameters=[{"yaml_filename": LaunchConfiguration("map_yaml")}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_sim_map",
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("map_free_mode")),
            parameters=[{"autostart": True, "node_names": ["map_server"]}],
        ),

        # 6B. True Map-Free Online 2.5D/3D Traversability Mapper (when map_free_mode:=true)
        Node(
            package="sentry_sota_slam",
            executable="sota_relocalizer_node",
            name="sota_relocalizer_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("map_free_mode")),
            parameters=[{"map_path": "", "publish_map_to_odom": True}],
        ),
        Node(
            package="sentry_sota_slam",
            executable="online_traversability_node",
            name="online_traversability_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("map_free_mode")),
            parameters=[
                str(sota_share / "config" / "sota_slam.yaml"),
                {"mode": "map_free", "origin_x": -4.0, "origin_y": -4.0, "width_m": 36.0, "height_m": 24.0},
            ],
        ),

        # 7. Nav2 Full Autonomous Navigation Stack (directly driving /cmd_vel -> rmuc_sentry_sim_node)
        GroupAction(
            condition=IfCondition(LaunchConfiguration("enable_nav2")),
            actions=[
                SetRemap(src="/cmd_vel", dst="/cmd_vel_nav"),
                SetRemap(src="cmd_vel_smoothed", dst="/cmd_vel"),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(nav2_share / "launch" / "navigation_launch.py")),
                    launch_arguments={
                        "params_file": LaunchConfiguration("nav2_params"),
                        "autostart": "true",
                        "use_composition": "False",
                    }.items(),
                ),
            ],
        ),
        # 8. Optional Dynamic Obstacle Tracker (Track 2 MOT) & Decision BT (Track 3B) (fixes H11!)
        Node(
            package="mid360_nav_bringup",
            executable="dynamic_obstacle_node",
            name="dynamic_obstacle_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_dynamic_tracker")),
            parameters=[{
                "map_path": LaunchConfiguration("pcd_map"),
                "min_publish_speed": 0.25,
            }],
        ),
        Node(
            package="sentry_decision",
            executable="sentry_decision_node",
            name="sentry_decision_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_decision")),
            parameters=[{
                "observer_mode": False,
                "enable_nav_dispatch": True,
                "arena_profile": "rmuc_2025",
                "command_topic": "/cmd_vel",
            }],
        ),
    ])
