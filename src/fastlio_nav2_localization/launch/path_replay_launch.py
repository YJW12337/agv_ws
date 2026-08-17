# ============================================================================
# path_replay_launch.py — 路径回放 启动文件
#
# 所有节点均来自 cleaner 工作空间, 不依赖 scrubber_ws.
#
# 启动:
#   ros2 launch fastlio_nav2_localization path_replay_launch.py \
#     path_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml
#
# 说明:
#   - 启动 path_follower + path_loader (都在 fastlio_nav2_localization 包内)
#   - path_loader 加载 YAML → 发布到 /teach_path
#   - path_follower 从 /teach_path 读取 → Pure Pursuit 跟踪 → 发布 /cmd_vel
#   - 自动调用 /path_follower/start_follow 开始跟踪
#
# 可选:
#   - 使用 Nav2 模式:
#     ros2 launch fastlio_nav2_localization path_replay_launch.py \
#       path_file:=... use_nav2:=true
# ============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("fastlio_nav2_localization")

    path_file = LaunchConfiguration("path_file")
    use_nav2 = LaunchConfiguration("use_nav2")
    max_speed = LaunchConfiguration("max_speed")
    lookahead_base = LaunchConfiguration("lookahead_base")
    controller_type = LaunchConfiguration("controller_type")
    cross_track_gain = LaunchConfiguration("cross_track_gain")
    steering_gain = LaunchConfiguration("steering_gain")
    interp_step = LaunchConfiguration("interp_step")
    regulated_min_radius = LaunchConfiguration("regulated_min_radius")
    regulated_min_speed = LaunchConfiguration("regulated_min_speed")
    goal_tolerance_linear = LaunchConfiguration("goal_tolerance_linear")
    log_enabled = LaunchConfiguration("log_enabled")

    return LaunchDescription([
        DeclareLaunchArgument(
            "path_file",
            description="录制路径 YAML 文件的完整路径."),
        DeclareLaunchArgument(
            "use_nav2", default_value="false",
            description="使用 Nav2 navigate_through_poses 代替 path_follower."),
        DeclareLaunchArgument(
            "max_speed", default_value="0.25",
            description="最大线速度 (m/s)."),
        DeclareLaunchArgument(
            "lookahead_base", default_value="0.7",
            description="纯跟踪前视基础距离 (m)."),
        DeclareLaunchArgument(
            "controller_type", default_value="rpp",
            description="路径跟踪控制器: rpp / stanley / pure_pursuit."),
        DeclareLaunchArgument(
            "cross_track_gain", default_value="1.0",
            description="Stanley 横向误差修正增益."),
        DeclareLaunchArgument(
            "steering_gain", default_value="2.0",
            description="Stanley 转向总增益."),
        DeclareLaunchArgument(
            "interp_step", default_value="0.05",
            description="路径插值密度 (m)."),
        DeclareLaunchArgument(
            "regulated_min_radius", default_value="0.5",
            description="RPP 曲率限速: 转弯半径低于此值开始降速 (m)."),
        DeclareLaunchArgument(
            "regulated_min_speed", default_value="0.08",
            description="RPP 曲率限速: 急弯处最低速度 (m/s)."),
        DeclareLaunchArgument(
            "goal_tolerance_linear", default_value="0.2",
            description="终点判定距离 (m)."),
        DeclareLaunchArgument(
            "log_enabled", default_value="true",
            description="是否输出导航日志到 地图文件夹/导航log."),

        # ---- path_loader: 加载 YAML → 发布 /teach_path ----
        Node(
            package="fastlio_nav2_localization",
            executable="path_loader.py",
            name="path_loader",
            output="screen",
            parameters=[{
                "path_file": path_file,
                "publish_only": False,
                "auto_start": True,
                "use_nav2": use_nav2,
                "publish_rate": 1.0,
            }],
        ),

        # ---- path_follower (非 Nav2 模式) ----
        Node(
            package="fastlio_nav2_localization",
            executable="path_follower_node",
            name="path_follower",
            output="screen",
            parameters=[{
                "lookahead_base": lookahead_base,
                "max_speed": max_speed,
                "controller_type": controller_type,
                "cross_track_gain": cross_track_gain,
                "steering_gain": steering_gain,
                "interp_step": interp_step,
                "regulated_min_radius": regulated_min_radius,
                "regulated_min_speed": regulated_min_speed,
                "goal_tolerance_linear": goal_tolerance_linear,
                "global_frame": "map",
                "robot_frame": "base_footprint",
                "obstacle_enabled": True,
                "log_enabled": log_enabled,
            }],
        ),
    ])
