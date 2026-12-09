import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    fast_lio_share = get_package_share_directory("fast_lio")

    upstream_launch = os.path.join(share_dir, "launch", "nav2_teaser_bringup_launch.py")
    default_session_dir = "mapping_sessions/2026-06-12_15-29-00"
    default_teaser_config = os.path.join(share_dir, "config", "teaser_feature_relocalization_raw_rslidar.yaml")
    default_nav2_params = os.path.join(share_dir, "config", "nav2_teaser_wheel_odom_params.yaml")
    default_nav_to_pose_bt_xml = os.path.join(
        share_dir, "behavior_trees", "navigate_to_pose_navfn_with_controller_reset.xml"
    )
    default_rslidar_config = os.path.join(
        fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation.yaml"
    )
    default_navigation_log_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    teaser_config = LaunchConfiguration("teaser_config")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    nav_to_pose_bt_xml = LaunchConfiguration("nav_to_pose_bt_xml")
    rslidar_config = LaunchConfiguration("rslidar_config")
    raw_pointcloud_topic = LaunchConfiguration("raw_pointcloud_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_footprint_frame = LaunchConfiguration("base_footprint_frame")
    base_link_frame = LaunchConfiguration("base_link_frame")
    rslidar_frame = LaunchConfiguration("rslidar_frame")
    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")
    start_turn_on_robot = LaunchConfiguration("start_turn_on_robot")
    turn_on_robot_output = LaunchConfiguration("turn_on_robot_output")
    heartbeat_period_ms = LaunchConfiguration("heartbeat_period_ms")
    duty_send_period_ms = LaunchConfiguration("duty_send_period_ms")
    control_diagnostics_enabled = LaunchConfiguration("control_diagnostics_enabled")
    control_diagnostics_path = LaunchConfiguration("control_diagnostics_path")
    navigation_log_name = LaunchConfiguration("navigation_log_name")
    robot_cmd_vel_topic = LaunchConfiguration("robot_cmd_vel_topic")
    publish_tf = LaunchConfiguration("publish_tf")
    start_rslidar = LaunchConfiguration("start_rslidar")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_odom_bridge = LaunchConfiguration("start_odom_bridge")
    start_base_footprint_tf = LaunchConfiguration("start_base_footprint_tf")
    start_rslidar_tf = LaunchConfiguration("start_rslidar_tf")
    base_footprint_to_base_x = LaunchConfiguration("base_footprint_to_base_x")
    base_footprint_to_base_y = LaunchConfiguration("base_footprint_to_base_y")
    base_footprint_to_base_z = LaunchConfiguration("base_footprint_to_base_z")
    base_footprint_to_base_roll = LaunchConfiguration("base_footprint_to_base_roll")
    base_footprint_to_base_pitch = LaunchConfiguration("base_footprint_to_base_pitch")
    base_footprint_to_base_yaw = LaunchConfiguration("base_footprint_to_base_yaw")
    base_to_rslidar_x = LaunchConfiguration("base_to_rslidar_x")
    base_to_rslidar_y = LaunchConfiguration("base_to_rslidar_y")
    base_to_rslidar_z = LaunchConfiguration("base_to_rslidar_z")
    base_to_rslidar_roll = LaunchConfiguration("base_to_rslidar_roll")
    base_to_rslidar_pitch = LaunchConfiguration("base_to_rslidar_pitch")
    base_to_rslidar_yaw = LaunchConfiguration("base_to_rslidar_yaw")
    start_robot_description = LaunchConfiguration("start_robot_description")
    start_teaser = LaunchConfiguration("start_teaser")
    start_nav2 = LaunchConfiguration("start_nav2")
    log_level = LaunchConfiguration("log_level")
    aux_output = LaunchConfiguration("aux_output")
    teaser_output = LaunchConfiguration("teaser_output")

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value=default_session_dir,
            description="包含 poses_optimized.txt、keyframes、red_yellow_removed_map.pcd 和 Nav2 静态图的建图 session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([session_dir, "raycast_occupancy_grid.yaml"]),
            description="Nav2 map_server 加载的 raycast 占用栅格图 yaml。",
        ),
        DeclareLaunchArgument("teaser_config", default_value=default_teaser_config),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value=default_nav2_params,
            description="轮速 odom 专用 Nav2 参数文件，默认读取 /odom 和 base_footprint。",
        ),
        DeclareLaunchArgument(
            "nav_to_pose_bt_xml",
            default_value=default_nav_to_pose_bt_xml,
            description="与 GridBased Navfn 参数匹配的定点导航行为树。",
        ),
        DeclareLaunchArgument("rslidar_config", default_value=default_rslidar_config),
        DeclareLaunchArgument("raw_pointcloud_topic", default_value="/rslidar_points"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_footprint_frame", default_value="base_footprint"),
        DeclareLaunchArgument("base_link_frame", default_value="base_link"),
        DeclareLaunchArgument("rslidar_frame", default_value="rslidar"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "start_turn_on_robot",
            default_value="true",
            description="启动 turn_on_robot，发布 /odom、odom->base_footprint 并订阅 Nav2 cmd_vel 控制底盘。",
        ),
        DeclareLaunchArgument(
            "turn_on_robot_output",
            default_value="log",
            description="turn_on_robot 日志输出位置；调试 CAN 打开失败时可设为 screen。",
        ),
        DeclareLaunchArgument(
            "heartbeat_period_ms",
            default_value="500",
            description="底盘心跳周期（ms）。电控要求最慢 2Hz，即 500ms。",
        ),
        DeclareLaunchArgument(
            "duty_send_period_ms",
            default_value="100",
            description="占空比控制帧发送周期（ms）。电控要求 10Hz，即 100ms。",
        ),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=default_navigation_log_name,
            description="当前地图下本轮导航日志的时间目录名。",
        ),
        DeclareLaunchArgument(
            "control_diagnostics_enabled",
            default_value="true",
            description="逐帧记录 cmd_vel、占空比目标/输出和电机 ERPM 反馈。",
        ),
        DeclareLaunchArgument(
            "control_diagnostics_path",
            default_value=PathJoinSubstitution(
                [session_dir, "导航log", navigation_log_name, "turn_on_robot_control.csv"]
            ),
            description="底盘占空比控制诊断 CSV 路径。",
        ),
        DeclareLaunchArgument(
            "robot_cmd_vel_topic",
            default_value="/cmd_vel",
            description=(
                "转发给 turn_on_robot 的速度控制话题。遇障处理已移到 RPP，默认 /cmd_vel 直连；"
                "若启用 cmd_vel_safety_stop_node 则设为 /cmd_vel_safe。"
            ),
        ),
        DeclareLaunchArgument(
            "publish_tf",
            default_value="true",
            description="turn_on_robot 是否广播 odom->base_footprint TF；EKF 融合模式设 false 由 EKF 接管。",
        ),
        DeclareLaunchArgument("start_rslidar", default_value="true"),
        DeclareLaunchArgument("start_fastlio", default_value="false", description="raw-rslidar 模式默认不启动 FAST-LIO。"),
        DeclareLaunchArgument("start_odom_bridge", default_value="false", description="raw-rslidar 模式默认不启动 FAST-LIO odom/点云桥接。"),
        DeclareLaunchArgument("start_base_footprint_tf", default_value="true"),
        DeclareLaunchArgument(
            "start_rslidar_tf",
            default_value="true",
            description="补齐 base_link->rslidar 静态 TF，使原始雷达点云能进入 odom。",
        ),
        DeclareLaunchArgument("base_footprint_to_base_x", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_y", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_z", default_value="0.19"),
        DeclareLaunchArgument("base_footprint_to_base_roll", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_pitch", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_yaw", default_value="0.0"),
        DeclareLaunchArgument("base_to_rslidar_x", default_value="0.37"),
        DeclareLaunchArgument("base_to_rslidar_y", default_value="0.0"),
        DeclareLaunchArgument("base_to_rslidar_z", default_value="0.29"),
        DeclareLaunchArgument("base_to_rslidar_roll", default_value="-0.0058817596"),
        DeclareLaunchArgument("base_to_rslidar_pitch", default_value="-0.0053232542"),
        DeclareLaunchArgument("base_to_rslidar_yaw", default_value="-0.0055501470"),
        DeclareLaunchArgument("start_robot_description", default_value="true"),
        DeclareLaunchArgument("start_teaser", default_value="true"),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="warn"),
        DeclareLaunchArgument("aux_output", default_value="log"),
        DeclareLaunchArgument("teaser_output", default_value="screen"),

        Node(
            package="turn_on_robot",
            executable="turn_on_robot",
            name="serial_can_bridge_node",
            output=turn_on_robot_output,
            parameters=[
                {
                    "control_diagnostics_enabled": ParameterValue(
                        control_diagnostics_enabled, value_type=bool
                    ),
                    "control_diagnostics_path": ParameterValue(
                        control_diagnostics_path, value_type=str
                    ),
                    "control_diagnostics_flush_each_row": True,
                    "publish_tf": ParameterValue(publish_tf, value_type=bool),
                    "cmd_vel_topic": ParameterValue(robot_cmd_vel_topic, value_type=str),
                    "heartbeat_period_ms": ParameterValue(
                        heartbeat_period_ms, value_type=int
                    ),
                    "duty_send_period_ms": ParameterValue(
                        duty_send_period_ms, value_type=int
                    ),
                }
            ],
            remappings=[
                ("odom", "/odom"),
            ],
            condition=IfCondition(start_turn_on_robot),
        ),
        Node(
            package="rslidar_sdk",
            namespace="rslidar_sdk",
            executable="rslidar_sdk_node",
            name="rslidar_sdk_node",
            output=aux_output,
            parameters=[{"config_path": rslidar_config}],
            # 内存不足时内核 OOM killer 会挑 RSS 最大的进程杀，而驱动往往是最大的那个
            # （实测 anon-rss 3.2GB 被杀，见 journalctl -k "Out of memory: Killed process ...
            # rslidar_sdk_nod"）。加了 respawn 后，被杀会 2s 内自动重启，点云流恢复，
            # 不至于让整轮定位直接死掉（bevplace 那边的 cloud_stall 看门狗会同时报错提醒）。
            # glibc 对大块释放的默认行为会让每帧 2.2MB 的点云缓冲留在进程堆里不还给内核
            # （实测 RSS +11~12MB/s）。固定 mmap/trim 阈值后大块按 mmap 分配、释放即归还；
            # arena 限制到 2 个，避免每个线程各留一个堆区。与 rslidar 驱动其它 launch 一致。
            additional_env={
                "MALLOC_MMAP_THRESHOLD_": "131072",
                "MALLOC_TRIM_THRESHOLD_": "131072",
                "MALLOC_ARENA_MAX": "2",
            },
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(start_rslidar),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="raw_base_footprint_to_base_link",
            arguments=[
                "--x", base_footprint_to_base_x,
                "--y", base_footprint_to_base_y,
                "--z", base_footprint_to_base_z,
                "--roll", base_footprint_to_base_roll,
                "--pitch", base_footprint_to_base_pitch,
                "--yaw", base_footprint_to_base_yaw,
                "--frame-id", base_footprint_frame,
                "--child-frame-id", base_link_frame,
            ],
            output=aux_output,
            condition=IfCondition(start_base_footprint_tf),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="raw_base_link_to_rslidar",
            arguments=[
                "--x", base_to_rslidar_x,
                "--y", base_to_rslidar_y,
                "--z", base_to_rslidar_z,
                "--roll", base_to_rslidar_roll,
                "--pitch", base_to_rslidar_pitch,
                "--yaw", base_to_rslidar_yaw,
                "--frame-id", base_link_frame,
                "--child-frame-id", rslidar_frame,
            ],
            output=aux_output,
            condition=IfCondition(start_rslidar_tf),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(upstream_launch),
            launch_arguments={
                "session_dir": session_dir,
                "map": map_yaml,
                "nav2_params_file": nav2_params_file,
                "nav_to_pose_bt_xml": nav_to_pose_bt_xml,
                "teaser_config": teaser_config,
                "rslidar_config": rslidar_config,
                "pointcloud_topic": raw_pointcloud_topic,
                "map_frame": map_frame,
                "odom_frame": odom_frame,
                "base_frame": base_footprint_frame,
                "lidar_frame": rslidar_frame,
                "use_sim_time": use_sim_time,
                "rviz": rviz,
                "start_robot_description": start_robot_description,
                "start_fastlio": start_fastlio,
                "start_odom_bridge": start_odom_bridge,
                "source_already_ros_frame": "true",
                "start_teaser": start_teaser,
                "start_nav2": start_nav2,
                # 原始点云没有 FAST-LIO 去畸变和 ROS 轴转换，不能误接局部避障过滤链路。
                "start_local_obstacle_filter": "false",
                "log_level": log_level,
                "aux_output": aux_output,
                "teaser_output": teaser_output,
                "navigation_log_name": navigation_log_name,
            }.items(),
        ),
    ])
