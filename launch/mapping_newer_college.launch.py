#!/usr/bin/python3
# FAST-LIVO2 on the Newer College Multi-Camera Dataset (2021, Ouster OS0-128 + Alphasense)
# Usage:
#   ros2 launch fast_livo mapping_newer_college.launch.py use_rviz:=True
#   ros2 bag play <converted_bag_dir>

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("fast_livo")
    config_dir = os.path.join(share_dir, "config")
    rviz_config_file = os.path.join(share_dir, "rviz_cfg", "fast_livo2.rviz")

    use_rviz = LaunchConfiguration("use_rviz")
    params_file = LaunchConfiguration("params_file")
    camera_params_file = LaunchConfiguration("camera_params_file")

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="False"),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(config_dir, "NewerCollege2021.yaml"),
        ),
        DeclareLaunchArgument(
            "camera_params_file",
            default_value=os.path.join(config_dir, "camera_NewerCollege2021.yaml"),
        ),
        Node(
            package="fast_livo",
            executable="fastlivo_mapping",
            name="laserMapping",
            parameters=[params_file, camera_params_file],
            output="screen",
            # PCD is written on shutdown; give it time before launch escalates to SIGTERM/SIGKILL
            sigterm_timeout="120",
            sigkill_timeout="120",
        ),
        Node(
            condition=IfCondition(use_rviz),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config_file],
            output="screen",
        ),
    ])
