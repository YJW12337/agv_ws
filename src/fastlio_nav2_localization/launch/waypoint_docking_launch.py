# ============================================================================
# waypoint_docking_launch.py — 多点临时停靠点 启动文件
#
# 启动 waypoint_docking 编排器 + path_follower 底层执行器 (都在本包内).
#
# 使用流程:
#   1. 遥控机器人到停靠点, 依次调:
#        ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger
#   2. (可选) 保存 / 查看:
#        ros2 service call /waypoint_docking/save std_srvs/srv/Trigger
#        ros2 service call /waypoint_docking/list std_srvs/srv/Trigger
#   3. 开始执行:
#        ros2 service call /waypoint_docking/start std_srvs/srv/Trigger
#   4. 跳过当前停靠 (提前离开):
#        ros2 service call /waypoint_docking/skip std_srvs/srv/Trigger
#
# 也可直接用 YAML 文件启动 (points_file 指定预编辑好的停靠点):
#   ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
#     points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml
#
# 一条完整路线 + 沿途停靠点 (停靠点沿真实路线走, 复现弯道/绕障):
#   1. 用 path_recorder 录一条完整路线 (遥控走完整圈) → recorded_path_*.yaml
#   2. 用 add_current 在沿途每个停靠位置记下停靠点 → ~/save 保存
#   3. 回放时指定路线 + 停靠点:
#      ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
#        route_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
#        points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml
# ============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("fastlio_nav2_localization")

    points_file = LaunchConfiguration("points_file")
    route_file = LaunchConfiguration("route_file")
    default_stay_sec = LaunchConfiguration("default_stay_sec")
    arrive_tolerance = LaunchConfiguration("arrive_tolerance")
    controller_type = LaunchConfiguration("controller_type")
    max_speed = LaunchConfiguration("max_speed")
    lookahead_base = LaunchConfiguration("lookahead_base")
    cross_track_gain = LaunchConfiguration("cross_track_gain")
    steering_gain = LaunchConfiguration("steering_gain")
    interp_step = LaunchConfiguration("interp_step")
    regulated_min_radius = LaunchConfiguration("regulated_min_radius")
    regulated_min_speed = LaunchConfiguration("regulated_min_speed")
    goal_tolerance_linear = LaunchConfiguration("goal_tolerance_linear")
    log_enabled = LaunchConfiguration("log_enabled")

    return LaunchDescription([
        DeclareLaunchArgument(
            "points_file", default_value="",
            description="预编辑停靠点 YAML 的完整路径 (空 = 不自动加载, 用 add_current 录点)."),
        DeclareLaunchArgument(
            "route_file", default_value="",
            description="完整路线 (path_recorder 的 recorded_path YAML). 指定后停靠点沿路线走, 空=2点直线."),
        DeclareLaunchArgument(
            "default_stay_sec", default_value="5.0",
            description="默认停靠时长 (s)."),
        DeclareLaunchArgument(
            "arrive_tolerance", default_value="0.2",
            description="到达判定距离 (m)."),
        DeclareLaunchArgument(
            "controller_type", default_value="rpp",
            description="path_follower 控制器: rpp / stanley / pure_pursuit."),
        DeclareLaunchArgument(
            "max_speed", default_value="0.25",
            description="path_follower 最大线速度 (m/s)."),
        DeclareLaunchArgument(
            "lookahead_base", default_value="0.7",
            description="纯跟踪前视基础距离 (m)."),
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
            description="RPP 曲率限速转弯半径 (m)."),
        DeclareLaunchArgument(
            "regulated_min_speed", default_value="0.08",
            description="RPP 急弯最低速度 (m/s)."),
        DeclareLaunchArgument(
            "goal_tolerance_linear", default_value="0.2",
            description="path_follower 终点判定距离 (m)."),
        DeclareLaunchArgument(
            "log_enabled", default_value="true",
            description="是否输出导航日志到 地图文件夹/导航log."),

        # ---- waypoint_docking 编排器 ----
        Node(
            package="fastlio_nav2_localization",
            executable="waypoint_docking_node",
            name="waypoint_docking",
            output="screen",
            parameters=[{
                "robot_frame": "base_footprint",
                "global_frame": "map",
                "points_file": points_file,
                "route_file": route_file,
                "default_stay_sec": default_stay_sec,
                "arrive_tolerance": arrive_tolerance,
                "dock_rate": 10.0,
                "output_dir": os.path.expanduser("~/cleaner/mapping_sessions"),
            }],
        ),

        # ---- path_follower 底层执行器 ----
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
                "auto_start": True,
                "log_enabled": log_enabled,
            }],
        ),
    ])
