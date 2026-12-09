# ============================================================================
# map_path_editor_launch.py — RViz 地图点选编辑路径 + 挑停靠点
#
# 启动:
#   ros2 launch fastlio_nav2_localization map_path_editor_launch.py
#
# 载入已有路线来挑停靠点:
#   ros2 launch fastlio_nav2_localization map_path_editor_launch.py \
#     path_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
#     dock_indices:="3,7,12"
#
# RViz 配置:
#   - Fixed Frame: map
#   - 工具栏 "+" 添加 "Publish Point" (点一下 = 加一个路径顶点)
#   - 添加 MarkerArray 显示: /map_path_editor/markers
#
# 操作:
#   停靠模式开:  ros2 service call /map_path_editor/dock_mode \
#                  std_srvs/srv/SetBool "{data: true}"
#   标记光标点:  ros2 service call /map_path_editor/mark_dock std_srvs/srv/Trigger
#   移动光标:    ros2 service call /map_path_editor/next std_srvs/srv/Trigger
#   撤销/清空:   ros2 service call /map_path_editor/undo  /  /map_path_editor/clear
#   保存:        ros2 service call /map_path_editor/save std_srvs/srv/Trigger
# ============================================================================

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "output_dir", default_value=os.path.expanduser("~/cleaner/mapping_sessions"),
            description="保存根目录 (与录制/回放一致)."),
        DeclareLaunchArgument(
            "session_name", default_value="",
            description="session 名, 空 = 自动用最新的 session 目录."),
        DeclareLaunchArgument(
            "global_frame", default_value="map",
            description="路径所在坐标系."),
        DeclareLaunchArgument(
            "robot_frame", default_value="base_footprint",
            description="写入 YAML 的机器人帧 (与 path_recorder 一致)."),
        DeclareLaunchArgument(
            "click_topic", default_value="/clicked_point",
            description="RViz Publish Point 工具发布的话题."),
        DeclareLaunchArgument(
            "min_point_distance", default_value="0.10",
            description="两点最小间距 (m), 小于此值的点击忽略 (防手抖)."),
        DeclareLaunchArgument(
            "densify_spacing", default_value="5.0",
            description="自动加密间距 (m): 相邻两次点击之间按 <= 此距离插入插值点; 0=关闭."),
        DeclareLaunchArgument(
            "dock_stay_sec", default_value="30.0",
            description="停靠点默认停留时长 (s)."),
        DeclareLaunchArgument(
            "path_file", default_value="",
            description="可选: 启动时载入已有 recorded_path YAML, 直接在它上面挑停靠点."),
        DeclareLaunchArgument(
            "dock_indices", default_value="",
            description='可选: 直接按索引标记停靠点, 如 "3,7,12".'),

        Node(
            package="fastlio_nav2_localization",
            executable="map_path_editor.py",
            name="map_path_editor",
            output="screen",
            parameters=[{
                "output_dir": LaunchConfiguration("output_dir"),
                "session_name": LaunchConfiguration("session_name"),
                "global_frame": LaunchConfiguration("global_frame"),
                "robot_frame": LaunchConfiguration("robot_frame"),
                "click_topic": LaunchConfiguration("click_topic"),
                "min_point_distance": LaunchConfiguration("min_point_distance"),
                "densify_spacing": LaunchConfiguration("densify_spacing"),
                "dock_stay_sec": LaunchConfiguration("dock_stay_sec"),
                "path_file": LaunchConfiguration("path_file"),
                "dock_indices": LaunchConfiguration("dock_indices"),
            }],
        ),
    ])
