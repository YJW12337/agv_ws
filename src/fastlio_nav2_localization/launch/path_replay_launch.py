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
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("fastlio_nav2_localization")

    path_file = LaunchConfiguration("path_file")
    use_nav2 = LaunchConfiguration("use_nav2")
    max_speed = LaunchConfiguration("max_speed")
    lookahead_base = LaunchConfiguration("lookahead_base")
    lookahead_min = LaunchConfiguration("lookahead_min")
    lookahead_max = LaunchConfiguration("lookahead_max")
    controller_type = LaunchConfiguration("controller_type")
    turn_mode = LaunchConfiguration("turn_mode")
    straight_steer_enabled = LaunchConfiguration("straight_steer_enabled")
    straight_steer_vx = LaunchConfiguration("straight_steer_vx")
    straight_steer_max_wz = LaunchConfiguration("straight_steer_max_wz")
    waypoint_tolerance = LaunchConfiguration("waypoint_tolerance")
    in_place_skip_deg = LaunchConfiguration("in_place_skip_deg")
    cross_track_gain = LaunchConfiguration("cross_track_gain")
    steering_gain = LaunchConfiguration("steering_gain")
    interp_step = LaunchConfiguration("interp_step")
    regulated_min_radius = LaunchConfiguration("regulated_min_radius")
    regulated_min_speed = LaunchConfiguration("regulated_min_speed")
    goal_tolerance_linear = LaunchConfiguration("goal_tolerance_linear")
    log_enabled = LaunchConfiguration("log_enabled")
    obstacle_stop_dist = LaunchConfiguration("obstacle_stop_dist")
    obstacle_min_range = LaunchConfiguration("obstacle_min_range")
    obstacle_half_width = LaunchConfiguration("obstacle_half_width")
    obstacle_height_min = LaunchConfiguration("obstacle_height_min")
    obstacle_height_max = LaunchConfiguration("obstacle_height_max")
    obstacle_min_points = LaunchConfiguration("obstacle_min_points")
    obstacle_clear_time = LaunchConfiguration("obstacle_clear_time")
    robot_frame = LaunchConfiguration("robot_frame")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    dds_localhost_only = LaunchConfiguration("dds_localhost_only")

    return LaunchDescription([
        # DDS 只走回环：必须和 nav2_bevplace_fastlio_odom_launch.py 一致，否则这个
        # launch 里的节点和定位/底盘根本互相看不见（表现是 follower 一直查不到
        # map->base_link、也收不到点云，看起来像定位挂了）。原因见那个 launch 的注释。
        DeclareLaunchArgument(
            "dds_localhost_only",
            default_value="true",
            description="DDS 只走回环（ROS_LOCALHOST_ONLY=1 + CYCLONEDDS_URI）。"
            "必须和定位 launch 用同一个值；需要笔记本远程看话题时两边都设 false。",
        ),
        SetEnvironmentVariable(
            "ROS_LOCALHOST_ONLY", "1", condition=IfCondition(dds_localhost_only)
        ),
        SetEnvironmentVariable(
            "CYCLONEDDS_URI",
            "file://"
            + os.path.join(pkg_share, "config", "cyclonedds_localhost.xml"),
            condition=IfCondition(dds_localhost_only),
        ),
        DeclareLaunchArgument(
            "path_file",
            description="录制路径 YAML 文件的完整路径."),
        DeclareLaunchArgument(
            "robot_frame", default_value="base_link",
            description="TF 子帧。URDF 里 base_footprint 与 base_link 的 origin 都是 0 0 0，"
            "但 FAST-LIO 当 odom 时只发布 odom->base_link，base_footprint 会从 tf 树里消失。"),
        DeclareLaunchArgument(
            "pointcloud_topic", default_value="/cloud_registered_imu",
            description="遇障停用的点云（ROS 轴、imu_link 系）。轮速/原始雷达模式可改成 "
            "/cloud_registered_imu_raw。指向一个没人发布的 topic 时避障会静默失效。"),
        DeclareLaunchArgument(
            "use_nav2", default_value="false",
            description="使用 Nav2 navigate_through_poses 代替 path_follower."),
        DeclareLaunchArgument(
            "max_speed", default_value="0.25",
            description="最大线速度 (m/s)."),
        DeclareLaunchArgument(
            "lookahead_base", default_value="1.0",
            description="纯跟踪前视基础距离 (m)."),
        DeclareLaunchArgument(
            "lookahead_min", default_value="0.8",
            description="纯跟踪前视距离下限 (m), 弯道处 Ld 的地板 (越大摆头越小)."),
        DeclareLaunchArgument(
            "lookahead_max", default_value="1.5",
            description="纯跟踪前视距离上限 (m), 直线段看得更远、越过拐角."),
        DeclareLaunchArgument(
            "controller_type", default_value="rpp",
            description="路径跟踪控制器: rpp / stanley / pure_pursuit."),
        DeclareLaunchArgument(
            "turn_mode", default_value="in_place",
            description="转向方式: in_place=只支持原地转向(直行→停稳→原地转→直行, "
                        "行驶中角速度恒为 0); arc=老行为(边走边转, 只在大拐角停转)."),
        DeclareLaunchArgument(
            "in_place_skip_deg", default_value="30.0",
            description="换 waypoint 时，下一段与车头夹角小于此值就不停车继续直行 (度)。"
                        "太小(如 3°)会在直道每个 waypoint 触发原地转，造成左右甩。"),
        DeclareLaunchArgument(
            "waypoint_tolerance", default_value="0.25",
            description="原地转向模式的中间 waypoint 到达半径 (m)."),
        DeclareLaunchArgument(
            "straight_steer_enabled", default_value="true",
            description="直线段边走边转纠偏: true=直行段内的角度差按限速边走边转修回来; "
                        "false=老行为(直行 ω 恒为 0, 横向偏出 in_place_max_cte 就停车重瞄). "
                        "两者都只在路径点自身的转角上原地转向."),
        DeclareLaunchArgument(
            "straight_steer_vx", default_value="0.12",
            description="纠偏时的限速 (m/s). 底盘带速转向滞后 ~0.6s, 速度越低越不像画弧."),
        DeclareLaunchArgument(
            "straight_steer_max_wz", default_value="0.25",
            description="纠偏角速度上限 (rad/s). 只是抹平角度差, 不该超过 max_angular_speed."),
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
            "goal_tolerance_linear", default_value="0.4",
            description="终点判定距离 (m)."),
        DeclareLaunchArgument(
            "log_enabled", default_value="true",
            description="是否输出导航日志到 地图文件夹/导航log."),
        DeclareLaunchArgument(
            "obstacle_stop_dist", default_value="0.80",
            description="前向最远检测距离 (m, 距雷达). 输入是 ROS 轴云, x 为前向; "
                        "旧版这里误当 z 用, 实际窗压在车顶前沿上, 会假报障碍."),
        DeclareLaunchArgument(
            "obstacle_min_range", default_value="0.30",
            description="前向最近检测距离 (m, 距雷达). 屏蔽车头/雷达护罩附近的自身回波."),
        DeclareLaunchArgument(
            "obstacle_half_width", default_value="0.30",
            description="障碍检测横向半宽 ±y (m)."),
        DeclareLaunchArgument(
            "obstacle_height_min", default_value="0.08",
            description="障碍检测离地高度下界 (m)."),
        DeclareLaunchArgument(
            "obstacle_height_max", default_value="0.45",
            description="障碍检测离地高度上界 (m)."),
        DeclareLaunchArgument(
            "obstacle_min_points", default_value="15",
            description="触发避障停下的最少障碍点数 (5 点太容易踩到雨滴/自反射噪声)."),
        DeclareLaunchArgument(
            "obstacle_clear_time", default_value="1.0",
            description="障碍清除后恢复跟踪的延时 (s)."),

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
                # 路径文件存的是 odom 原坐标, 这里搬到 map; 搬运只做一次, 之后固定.
                "target_frame": "map",
                "align_mode": "robot_start",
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
                "lookahead_min": lookahead_min,
                "lookahead_max": lookahead_max,
                "max_speed": max_speed,
                "controller_type": controller_type,
                "turn_mode": turn_mode,
                "waypoint_tolerance": waypoint_tolerance,
                "straight_steer_enabled": straight_steer_enabled,
                "in_place_skip_deg": in_place_skip_deg,
                "straight_steer_vx": straight_steer_vx,
                "straight_steer_max_wz": straight_steer_max_wz,
                "cross_track_gain": cross_track_gain,
                "steering_gain": steering_gain,
                "interp_step": interp_step,
                "regulated_min_radius": regulated_min_radius,
                "regulated_min_speed": regulated_min_speed,
                "goal_tolerance_linear": goal_tolerance_linear,
                # 只合并"原地转向"那串密集点 (位置几乎不动、朝向转了一大截 → 一个角点).
                # 不做任何几何平滑: 录制路径的位置原样用, 一个点都不挪.
                "path_merge_inplace_enabled": True,
                "global_frame": "map",
                "robot_frame": robot_frame,
                "obstacle_enabled": True,
                "pointcloud_topic": pointcloud_topic,
                "obstacle_stop_dist": obstacle_stop_dist,
                "obstacle_min_range": obstacle_min_range,
                "obstacle_half_width": obstacle_half_width,
                "obstacle_height_min": obstacle_height_min,
                "obstacle_height_max": obstacle_height_max,
                "obstacle_min_points": obstacle_min_points,
                "obstacle_clear_time": obstacle_clear_time,
                "log_enabled": log_enabled,
            }],
        ),
    ])
