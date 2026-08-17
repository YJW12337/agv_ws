# ============================================================================
# path_recorder_launch.py — 示教路径录制器 启动文件
#
# 启动:
#   ros2 launch fastlio_nav2_localization path_recorder_launch.py
#
# 带参数:
#   ros2 launch fastlio_nav2_localization path_recorder_launch.py \
#     output_dir:=~/cleaner/mapping_sessions \
#     global_frame:=map \
#     auto_record:=true
#
# 使用说明:
#   - auto_record=true (默认): 监控 /cmd_vel, 检测到人工控制自动录制
#   - auto_record=false: 手动通过 service 控制
#     ros2 service call /path_recorder/start std_srvs/srv/Trigger
#     ros2 service call /path_recorder/finish std_srvs/srv/Trigger
# ============================================================================

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_frame", default_value="base_footprint",
            description="TF child frame for recording."),
        DeclareLaunchArgument(
            "global_frame", default_value="map",
            description="TF parent frame (TEASER provides map→odom)."),
        DeclareLaunchArgument(
            "record_rate", default_value="10.0",
            description="Sampling rate (Hz)."),
        DeclareLaunchArgument(
            "min_point_distance", default_value="0.05",
            description="Min distance between sampled points (m)."),
        DeclareLaunchArgument(
            "simplify_epsilon", default_value="0.02",
            description="Douglas-Peucker simplification epsilon (m)."),
        DeclareLaunchArgument(
            "auto_record", default_value="true",
            description="Auto-detect human control from /cmd_vel."),
        DeclareLaunchArgument(
            "idle_timeout", default_value="3.0",
            description="Auto-stop after cmd_vel idle (seconds)."),
        DeclareLaunchArgument(
            "output_dir",
            default_value=os.path.expanduser("~/cleaner/mapping_sessions"),
            description="Output root directory."),
        DeclareLaunchArgument(
            "session_name", default_value="",
            description="Session name, empty = auto-detect latest."),
        DeclareLaunchArgument(
            "log_enabled", default_value="true",
            description="是否输出录制日志到 地图文件夹/导航log."),

        Node(
            package="fastlio_nav2_localization",
            executable="path_recorder_node",
            name="path_recorder",
            output="screen",
            parameters=[{
                "robot_frame": LaunchConfiguration("robot_frame"),
                "global_frame": LaunchConfiguration("global_frame"),
                "record_rate": LaunchConfiguration("record_rate"),
                "min_point_distance": LaunchConfiguration("min_point_distance"),
                "simplify_epsilon": LaunchConfiguration("simplify_epsilon"),
                "auto_record": LaunchConfiguration("auto_record"),
                "idle_timeout": LaunchConfiguration("idle_timeout"),
                "output_dir": LaunchConfiguration("output_dir"),
                "session_name": LaunchConfiguration("session_name"),
                "log_enabled": LaunchConfiguration("log_enabled"),
            }],
        ),
    ])
