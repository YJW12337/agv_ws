# ============================================================================
# teach_record_launch.py — 一键录制: 完整路线 + 沿途停靠点
#
# 同时启动 path_recorder (录路线) + waypoint_docking (录停靠点).
# 不启动 path_follower (录制阶段是人工遥控, 无需自动跟踪).
#
# 使用流程:
#   ros2 launch fastlio_nav2_localization teach_record_launch.py
#
#   1. 遥控机器人走完整圈 (path_recorder 检测到 /cmd_vel 自动开始录制),
#      途中在每个停靠位置停一下, 调:
#        ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger
#   2. 走完后手动结束路线录制:
#        ros2 service call /path_recorder/finish std_srvs/srv/Trigger
#      停靠点保存:
#        ros2 service call /waypoint_docking/save std_srvs/srv/Trigger
#
# 之后回放 (沿路线依次停靠):
#   ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
#     route_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
#     points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml
# ============================================================================

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    output_dir = LaunchConfiguration("output_dir")
    session_name = LaunchConfiguration("session_name")
    robot_frame = LaunchConfiguration("robot_frame")
    global_frame = LaunchConfiguration("global_frame")
    default_stay_sec = LaunchConfiguration("default_stay_sec")
    auto_record = LaunchConfiguration("auto_record")
    min_point_distance = LaunchConfiguration("min_point_distance")
    simplify_epsilon = LaunchConfiguration("simplify_epsilon")
    log_enabled = LaunchConfiguration("log_enabled")

    return LaunchDescription([
        DeclareLaunchArgument(
            "output_dir",
            default_value=os.path.expanduser("~/cleaner/mapping_sessions"),
            description="录制输出根目录 (路线 + 停靠点都存这里)."),
        DeclareLaunchArgument(
            "session_name", default_value="",
            description="session 名, 空 = 自动探测最新 session 目录."),
        DeclareLaunchArgument(
            "robot_frame", default_value="base_footprint",
            description="TF child frame."),
        DeclareLaunchArgument(
            "global_frame", default_value="map",
            description="TF parent frame (TEASER 提供 map→odom)."),
        DeclareLaunchArgument(
            "default_stay_sec", default_value="5.0",
            description="每个停靠点默认停靠时长 (s)."),
        DeclareLaunchArgument(
            "auto_record", default_value="true",
            description="检测到 /cmd_vel 人工控制自动开始录制; 结束用手动 /path_recorder/finish."),
        DeclareLaunchArgument(
            "min_point_distance", default_value="0.05",
            description="路线采样最小点距 (m)."),
        DeclareLaunchArgument(
            "simplify_epsilon", default_value="0.02",
            description="路线 Douglas-Peucker 简化 epsilon (m)."),
        DeclareLaunchArgument(
            "log_enabled", default_value="true",
            description="是否输出录制日志到 地图文件夹/导航log."),

        # ---- 录路线 ----
        Node(
            package="fastlio_nav2_localization",
            executable="path_recorder_node",
            name="path_recorder",
            output="screen",
            parameters=[{
                "robot_frame": robot_frame,
                "global_frame": global_frame,
                "record_rate": 10.0,
                "min_point_distance": min_point_distance,
                "simplify_epsilon": simplify_epsilon,
                "auto_record": auto_record,
                "output_dir": output_dir,
                "session_name": session_name,
                "log_enabled": log_enabled,
            }],
        ),

        # ---- 录停靠点 (不启动 path_follower) ----
        Node(
            package="fastlio_nav2_localization",
            executable="waypoint_docking_node",
            name="waypoint_docking",
            output="screen",
            parameters=[{
                "robot_frame": robot_frame,
                "global_frame": global_frame,
                "points_file": "",
                "route_file": "",
                "default_stay_sec": default_stay_sec,
                "arrive_tolerance": 0.2,
                "arrive_yaw_tolerance": 0.25,
                "dock_rate": 10.0,
                "output_dir": output_dir,
                "session_name": session_name,
            }],
        ),
    ])
