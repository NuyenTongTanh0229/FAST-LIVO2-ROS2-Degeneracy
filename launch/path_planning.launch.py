#!/usr/bin/python3
# Nav2 path planning on a map built by FAST-LIVO2 (planning only, no robot).
# Usage:
#   ros2 launch fast_livo path_planning.launch.py map:=/abs/path/to/map.yaml

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("fast_livo")
    params_file = os.path.join(share_dir, "config", "nav2_planner.yaml")
    rviz_file = os.path.join(share_dir, "rviz_cfg", "path_planning.rviz")

    map_yaml = LaunchConfiguration("map")
    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([
        DeclareLaunchArgument("map", description="Full path to map.yaml from pcd_to_map.py"),
        DeclareLaunchArgument("use_rviz", default_value="True"),

        # Robot (base_link) sits at the map origin = where SLAM started.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_base_link",
            arguments=["--frame-id", "map", "--child-frame-id", "base_link"],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            parameters=[params_file, {"yaml_filename": map_yaml}],
            output="screen",
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=[params_file],
            output="screen",
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_planning",
            parameters=[params_file],
            output="screen",
        ),
        Node(
            package="fast_livo",
            executable="nav2_goal_planner.py",
            name="nav2_goal_planner",
            output="screen",
        ),
        Node(
            condition=IfCondition(use_rviz),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_file],
            output="screen",
        ),
    ])
