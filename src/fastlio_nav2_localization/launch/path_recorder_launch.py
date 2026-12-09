# ============================================================================
# path_recorder_launch.py — 示教路径录制器 启动文件
#
# 启动:
#   ros2 launch fastlio_nav2_localization path_recorder_launch.py
#
# 带参数:
#   ros2 launch fastlio_nav2_localization path_recorder_launch.py \
#     output_dir:=~/cleaner/mapping_sessions \
#     odom_frame:=odom \
#     auto_record:=true
#
# 录制坐标: 直接采 odom->robot_frame, **不做任何对齐**, YAML 里
# global_frame 就写 odom. 把路径放到 map 下是回放端的事
# (path_loader 的 align_mode), 录制端不再有 odom→map 锚点/跳变门/转向折叠.
#
# 使用说明:
#   - auto_record=true (默认): 监控 /cmd_vel, 检测到人工控制自动录制
#   - auto_record=false: 手动通过 service 控制
#     ros2 service call /path_recorder/start std_srvs/srv/Trigger
#     ros2 service call /path_recorder/finish std_srvs/srv/Trigger
#
# 其它可调 (见下方 DeclareLaunchArgument):
#   record_only_when_moving:=true/false   静止时不采点
#   path_point_spacing:=5.0               存盘抽稀: 每 <=5m 一个路径点 (只丢点, 不改点)
#   inplace_keep_yaw_deg:=30              原地转向段整段保留 (入弯点+出弯点)
#   path_corner_tol:=0.15                 拐点保护: 偏离首尾弦超过它的点也保留
# ============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    dds_localhost_only = LaunchConfiguration("dds_localhost_only")

    return LaunchDescription([
        # DDS 只走回环：必须和定位 launch 一致，否则录不到 TF（表现是整条轨迹空）。
        # 用轮速 odom 且没开 localhost-only 的老流程，两边都传 dds_localhost_only:=false。
        DeclareLaunchArgument(
            "dds_localhost_only", default_value="true",
            description="DDS 只走回环（ROS_LOCALHOST_ONLY=1 + CYCLONEDDS_URI）。"),
        SetEnvironmentVariable(
            "ROS_LOCALHOST_ONLY", "1", condition=IfCondition(dds_localhost_only)
        ),
        SetEnvironmentVariable(
            "CYCLONEDDS_URI",
            "file://" + os.path.join(share_dir, "config", "cyclonedds_localhost.xml"),
            condition=IfCondition(dds_localhost_only),
        ),
        DeclareLaunchArgument(
            "robot_frame", default_value="base_link",
            description="TF child frame for recording。URDF 里 base_footprint 与 base_link 的 "
            "origin 都是 0 0 0，但 FAST-LIO 当 odom 时只发布 odom->base_link。"),
        DeclareLaunchArgument(
            "record_rate", default_value="10.0",
            description="Sampling rate (Hz)."),
        DeclareLaunchArgument(
            "min_point_distance", default_value="0.05",
            description="Min distance between sampled points (m)."),
        DeclareLaunchArgument(
            "path_point_spacing", default_value="5.0",
            description="存盘抽稀: 每 <= 这么多米留一个路径点 (m)."),
        DeclareLaunchArgument(
            "path_corner_tol", default_value="0.15",
            description="拐点保护: 偏离首尾弦超过它的点也保留 (m). "
                        "直线段偏离≈0, 所以直线就是 path_point_spacing 一点."),
        DeclareLaunchArgument(
            "inplace_keep_dist", default_value="0.30",
            description="原地转向判定: 段内点到段首的最大位移 (m)."),
        DeclareLaunchArgument(
            "inplace_keep_yaw_deg", default_value="30.0",
            description="原地转向判定: 段内累计转角下限 (deg). 超过就整段保留入弯/出弯点."),
        DeclareLaunchArgument(
            "auto_record", default_value="true",
            description="Auto-detect human control from /cmd_vel (开始录制)."),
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
        DeclareLaunchArgument(
            "odom_frame", default_value="odom",
            description="录制用的里程计帧 (FAST-LIO/轮速 odom). 路径原样存在这一帧里, "
                        "回放时由 path_loader 对齐到 map."),
        DeclareLaunchArgument(
            "record_only_when_moving", default_value="true",
            description="[开关] 静止门: 速度持续低于 min_record_speed 时不采点."),
        DeclareLaunchArgument(
            "min_record_speed", default_value="0.05",
            description="静止门速度阈值 (m/s)."),
        DeclareLaunchArgument(
            "still_time", default_value="0.5",
            description="静止门: 低于阈值持续多久才判静止 (s)."),
        Node(
            package="fastlio_nav2_localization",
            executable="path_recorder_node",
            name="path_recorder",
            output="screen",
            parameters=[{
                "robot_frame": LaunchConfiguration("robot_frame"),
                "record_rate": LaunchConfiguration("record_rate"),
                "min_point_distance": LaunchConfiguration("min_point_distance"),
                "path_point_spacing": LaunchConfiguration("path_point_spacing"),
                "path_corner_tol": LaunchConfiguration("path_corner_tol"),
                "inplace_keep_dist": LaunchConfiguration("inplace_keep_dist"),
                "inplace_keep_yaw_deg": LaunchConfiguration("inplace_keep_yaw_deg"),
                "auto_record": LaunchConfiguration("auto_record"),
                "output_dir": LaunchConfiguration("output_dir"),
                "session_name": LaunchConfiguration("session_name"),
                "log_enabled": LaunchConfiguration("log_enabled"),
                "odom_frame": LaunchConfiguration("odom_frame"),
                "record_only_when_moving": LaunchConfiguration("record_only_when_moving"),
                "min_record_speed": LaunchConfiguration("min_record_speed"),
                "still_time": LaunchConfiguration("still_time"),
            }],
        ),
    ])
