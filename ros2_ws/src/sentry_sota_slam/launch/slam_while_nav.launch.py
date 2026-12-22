"""True simultaneous mapping & navigation (SLAM-while-navigating) or prior-hybrid launch."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("sentry_sota_slam"))
    default_cfg = str(share / "config" / "sota_slam.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("params_file", default_value=default_cfg),
        DeclareLaunchArgument(
            "mode",
            default_value="map_free",
            choices=["map_free", "hybrid_prior"],
            description="map_free = true 边建图边导航 (no prior map); hybrid_prior = prior map + live obstacles.",
        ),
        DeclareLaunchArgument("pcd_map", default_value=""),
        DeclareLaunchArgument("input_topic", default_value="/lidar/points_fused"),
        DeclareLaunchArgument("enable_relocalizer", default_value="true"),
        DeclareLaunchArgument("enable_online_mapper", default_value="true"),
        Node(
            package="sentry_sota_slam",
            executable="sota_relocalizer_node",
            name="sota_relocalizer_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_relocalizer")),
            parameters=[
                LaunchConfiguration("params_file"),
                {
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                    "map_path": LaunchConfiguration("pcd_map"),
                    "input_topic": LaunchConfiguration("input_topic"),
                },
            ],
        ),
        Node(
            package="sentry_sota_slam",
            executable="online_traversability_node",
            name="online_traversability_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_online_mapper")),
            parameters=[
                LaunchConfiguration("params_file"),
                {
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                    "mode": LaunchConfiguration("mode"),
                    "prior_pcd_path": LaunchConfiguration("pcd_map"),
                    "input_topic": LaunchConfiguration("input_topic"),
                },
            ],
        ),
    ])
