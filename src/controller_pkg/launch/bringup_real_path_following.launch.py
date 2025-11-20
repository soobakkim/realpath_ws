from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    max_speed_kmh = LaunchConfiguration("max_speed_kmh")
    max_angular = LaunchConfiguration("max_angular")
    cruise_speed = LaunchConfiguration("cruise_speed")
    lookahead_distance = LaunchConfiguration("lookahead_distance")
    min_speed = LaunchConfiguration("min_speed")
    db_path = LaunchConfiguration("db_path")
    goal_tolerance = LaunchConfiguration("goal_tolerance")

    localization_share = get_package_share_directory("localization")
    ekf_launch_path = os.path.join(localization_share, "launch", "global_ekf_launch.py")

    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ekf_launch_path)
    )

    path_follower_node = Node(
        package="controller_pkg",
        executable="path_follower",
        name="path_follower",
        output="screen",
        parameters=[
            {"lookahead_distance": lookahead_distance},
            {"cruise_speed": cruise_speed},
            {"min_speed": min_speed},
            {"max_angular": max_angular},
            {"db_path": db_path},
            {"goal_tolerance": goal_tolerance},
        ],
    )

    erp42_node = Node(
        package="erp42_driver",
        executable="erp42_driver_node",
        name="erp42_driver_node",
        output="screen",
        parameters=[
            {"max_speed_kmh": max_speed_kmh},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "max_speed_kmh",
                default_value="5.0",
                description="Max ERP-42 speed in km/h",
            ),
            DeclareLaunchArgument(
                "max_angular",
                default_value="0.3",
                description="Max angular velocity [rad/s] for path follower",
            ),
            DeclareLaunchArgument(
                "cruise_speed",
                default_value="0.5",
                description="Cruise speed [m/s] for path follower",
            ),
            DeclareLaunchArgument(
                "min_speed",
                default_value="0.2",
                description="Minimum speed [m/s] when slowing down",
            ),
            DeclareLaunchArgument(
                "lookahead_distance",
                default_value="2.0",
                description="Lookahead distance [m] for path follower",
            ),
            DeclareLaunchArgument(
                "goal_tolerance",
                default_value="0.5",
                description="Distance [m] to consider goal reached",
            ),
            DeclareLaunchArgument(
                "db_path",
                default_value="/mnt/c/realpath_ws/data/paths/gps_path_20251119.db",
                description="Path DB file for path follower",
            ),
            ekf_launch,
            path_follower_node,
            erp42_node,
        ]
    )