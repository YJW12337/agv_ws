"""RSAIRY/FAST-LIO + BEVPlace++ A_all + Nav2 一键导航链路。"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    package_prefix = get_package_prefix("fastlio_nav2_localization")
    workspace_root = os.path.dirname(os.path.dirname(package_prefix))

    base_bringup = os.path.join(share_dir, "launch", "nav2_teaser_bringup_launch.py")
    config = LaunchConfiguration("config")
    local_tracking_config = LaunchConfiguration("local_tracking_config")
    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    lattice_filepath = LaunchConfiguration("lattice_filepath")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    bevplace_python = LaunchConfiguration("bevplace_python")
    checkpoint = LaunchConfiguration("checkpoint")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_nav2 = LaunchConfiguration("start_nav2")
    start_nav2_navigation = LaunchConfiguration("start_nav2_navigation")
    nav2_tf_wait_timeout_sec = LaunchConfiguration("nav2_tf_wait_timeout_sec")
    nav2_tf_stable_samples = LaunchConfiguration("nav2_tf_stable_samples")
    nav2_tf_max_age_sec = LaunchConfiguration("nav2_tf_max_age_sec")
    start_local_tracking = LaunchConfiguration("start_local_tracking")
    use_imu_fusion = LaunchConfiguration("use_imu_fusion")
    ekf_config = LaunchConfiguration("ekf_config")
    imu_republish_config = LaunchConfiguration("imu_republish_config")
    odom_bridge_enable_odom_input = LaunchConfiguration("odom_bridge_enable_odom_input")
    odom_bridge_publish_tf = LaunchConfiguration("odom_bridge_publish_tf")
    odom_bridge_publish_odom = LaunchConfiguration("odom_bridge_publish_odom")
    base_frame = LaunchConfiguration("base_frame")
    local_obstacle_height_reference_frame = LaunchConfiguration("local_obstacle_height_reference_frame")
    # 内层 nav2_teaser bringup 使用 rviz 参数关闭自身 RViz；这里必须使用独立参数，避免被内层覆盖。
    bevplace_rviz = LaunchConfiguration("bevplace_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    navigation_log_name = LaunchConfiguration("navigation_log_name")

    # 条件: 启动完整 Nav2 (map_server + navigation) 且启用 RViz → 等 lifecycle → 开 RViz
    nav2_full_and_rviz_expr = PythonExpression([
        "'", start_nav2, "' == 'true' and '", start_nav2_navigation, "' == 'true' and '", bevplace_rviz, "' == 'true'",
    ])
    # 条件: 精简模式 (无 Nav2 navigation) 或最少模式 (无 Nav2) 且启用 RViz → 直接开 RViz
    rviz_without_nav2_lifecycle_expr = PythonExpression([
        "'", bevplace_rviz, "' == 'true' and not ('", start_nav2, "' == 'true' and '", start_nav2_navigation, "' == 'true')",
    ])

    nav2_lifecycle_gate = Node(
        package="fastlio_nav2_localization",
        executable="wait_for_nav2_lifecycle_ready_node.py",
        name="wait_for_nav2_lifecycle_ready",
        output="screen",
        condition=IfCondition(nav2_full_and_rviz_expr),
    )
    bevplace_rviz_action = Node(
        package="rviz2",
        executable="rviz2",
        name="fastlio_nav2_bevplace_nav2_rviz",
        arguments=["-d", rviz_config],
        output="screen",
        additional_env={
            "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
            "LIBGL_ALWAYS_SOFTWARE": "0",
            "OGRE_RTT_MODE": "FBO",
        },
        condition=IfCondition(nav2_full_and_rviz_expr),
    )
    # Nav2 navigation 未全开时，RViz 直接启动，无需等 lifecycle
    bevplace_rviz_direct = Node(
        package="rviz2",
        executable="rviz2",
        name="fastlio_nav2_bevplace_nav2_rviz",
        arguments=["-d", rviz_config],
        output="screen",
        additional_env={
            "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
            "LIBGL_ALWAYS_SOFTWARE": "0",
            "OGRE_RTT_MODE": "FBO",
        },
        condition=IfCondition(rviz_without_nav2_lifecycle_expr),
    )

    def start_rviz_after_nav2(event, _context):
        if event.returncode == 0:
            return [LogInfo(msg="Nav2 已全部 active，启动 BEVPlace RViz，现可安全发送 Goal。"), bevplace_rviz_action]
        return [LogInfo(msg="[ERROR] Nav2 未全部进入 active，BEVPlace RViz Goal 未开放。")]

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-07-18_14-39-09",
            description="包含 A_all descriptor、全局 PCD 和 Nav2 栅格图的 mapping session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([session_dir, "raycast_occupancy_grid.yaml"]),
            description="Nav2 静态地图 YAML（raycast 占用栅格图）。",
        ),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value=os.path.join(share_dir, "config", "nav2_teaser_wheel_odom_params.yaml"),
            description="Nav2 参数文件；默认使用轮速 odom + base_footprint，可显式指定回退 Smac Lattice。",
        ),
        DeclareLaunchArgument(
            "lattice_filepath",
            default_value=os.path.join(
                share_dir,
                "config",
                "lattice",
                "5cm_resolution",
                "0.5m_turning_radius",
                "diff",
                "output.json",
            ),
            description="随定位包安装的差速 Smac Lattice 运动原语。",
        ),
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(share_dir, "config", "bevplace_relocalization.yaml"),
            description="BEVPlace 检索和 small_gicp verifier 参数。",
        ),
        DeclareLaunchArgument(
            "local_tracking_config",
            default_value=os.path.join(share_dir, "config", "teaser_feature_relocalization.yaml"),
            description="poses_optimized 局部跟踪和 small_gicp 参数。",
        ),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument(
            "bevplace_python",
            default_value=os.path.join(workspace_root, ".venv", "bevplace", "bin", "python"),
            description="包含 CUDA PyTorch、rclpy 的 Python。",
        ),
        DeclareLaunchArgument(
            "checkpoint",
            default_value=os.path.join(workspace_root, "CNN_weight", "model_best.pth.tar"),
            description="BEVPlace++ 模型权重。",
        ),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument(
            "start_nav2_navigation",
            default_value="true",
            description="在 map_server 基础上启动 Nav2 navigation 全栈。false=精简模式仅保留栅格地图。",
        ),
        DeclareLaunchArgument(
            "nav2_tf_wait_timeout_sec",
            default_value="60.0",
            description="等待 map/odom->base_link 完整 TF 链稳定后再启动 Nav2 navigation。",
        ),
        DeclareLaunchArgument("nav2_tf_stable_samples", default_value="5"),
        DeclareLaunchArgument("nav2_tf_max_age_sec", default_value="0.3"),
        DeclareLaunchArgument(
            "start_local_tracking",
            default_value="false",
            description="方案一：BEVPlace verifier 直接发布 map->odom，默认关闭 TEASER 局部跟踪。",
        ),
        DeclareLaunchArgument(
            "use_imu_fusion",
            default_value="false",
            description="启动 robot_localization EKF 融合轮速 + 雷达 IMU，输出含 roll/pitch/yaw 的 odom->base_footprint。"
            "启用时需把底盘 turn_on_robot 以 publish_tf:=false 启动，避免与 EKF 的 TF 冲突。",
        ),
        DeclareLaunchArgument(
            "ekf_config",
            default_value=os.path.join(share_dir, "config", "robot_localization_ekf.yaml"),
            description="robot_localization EKF 参数文件。",
        ),
        DeclareLaunchArgument(
            "imu_republish_config",
            default_value=os.path.join(share_dir, "config", "imu_republish.yaml"),
            description="rslidar IMU 轴转换 + 重发布参数文件。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_enable_odom_input",
            default_value="false",
            description="轮速 odom 模式设为 false，不订阅 FAST-LIO /Odometry。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_publish_tf",
            default_value="false",
            description="轮速 odom 模式设为 false，odom→base 由 serial_connect 发布。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_publish_odom",
            default_value="false",
            description="轮速 odom 模式设为 false，/odom 由 serial_connect 发布。",
        ),
        DeclareLaunchArgument(
            "base_frame",
            default_value="base_footprint",
            description="机器人基准帧；轮速模式使用 base_footprint。",
        ),
        DeclareLaunchArgument(
            "local_obstacle_height_reference_frame",
            default_value="base_footprint",
            description="局部障碍高度裁剪参考帧；轮速模式使用 base_footprint。",
        ),
        DeclareLaunchArgument(
            "bevplace_rviz",
            default_value="true",
            description="是否启动 BEVPlace 专用 RViz。",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(share_dir, "rviz", "fastlio_nav2_bevplace.rviz"),
        ),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=datetime.now().strftime("%Y-%m-%d_%H-%M-%S"),
            description="当前地图下本轮导航日志的时间目录名。",
        ),

        # 复用已经验证过的 direct RSAIRY -> FAST-LIO、odom bridge、Nav2 启动骨架，关闭 TEASER 防止抢占 map->odom。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_bringup),
            launch_arguments={
                "session_dir": session_dir,
                "map": map_yaml,
                "nav2_params_file": nav2_params_file,
                "lattice_filepath": lattice_filepath,
                "pointcloud_topic": pointcloud_topic,
                "start_fastlio": start_fastlio,
                "start_teaser": "false",
                "start_nav2": start_nav2,
                "start_nav2_navigation": start_nav2_navigation,
                "nav2_tf_wait_timeout_sec": nav2_tf_wait_timeout_sec,
                "nav2_tf_stable_samples": nav2_tf_stable_samples,
                "nav2_tf_max_age_sec": nav2_tf_max_age_sec,
                "rviz": "false",
                "navigation_log_name": navigation_log_name,
                "odom_bridge_enable_odom_input": odom_bridge_enable_odom_input,
                "odom_bridge_publish_tf": odom_bridge_publish_tf,
                "odom_bridge_publish_odom": odom_bridge_publish_odom,
                "base_frame": base_frame,
                "local_obstacle_height_reference_frame": local_obstacle_height_reference_frame,
            }.items(),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="bevplace_relocalization_node.py",
            name="bevplace_relocalization_node",
            prefix=bevplace_python,
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "bev_database_dir": "bevplace_prepared_accum2/A_all",
                    "bev_variant": "A_all",
                    "checkpoint": ParameterValue(checkpoint, value_type=str),
                    "pointcloud_topic": pointcloud_topic,
                    "publish_map_to_odom": False,
                    "allow_unverified_publish": False,
                    "auto_retry_until_localized": True,
                    # 方案一/方案二都保持 True：
                    #   方案一 (无 TEASER)：accept 后不设 localization_finished，持续按运动触发重新全局定位来纠偏。
                    #   方案二 (TEASER)：等待 TEASER 局部跟踪接管后再休眠。
                    "require_local_tracking_accept": True,
                    "local_tracking_status_topic": "/fastlio_nav2/bevplace/local_tracking/status",
                },
            ],
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="bevplace_registration_verifier_node",
            name="bevplace_registration_verifier_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "registration_backend": "small_gicp",
                    # 方案一 (start_local_tracking=false)：verifier 直接发布 map->odom。
                    # 方案二 (start_local_tracking=true)：verifier 只发种子给 TEASER，map->odom 由 TEASER 发布。
                    "publish_map_to_odom": PythonExpression(
                        ["'", start_local_tracking, "' == 'false'"]),
                    # 方案一 (无 TEASER)：verifier 直接发布 map->odom，也由它处理 RViz 手动初值
                    #   （/initialpose）。方案二 (TEASER)：手动初值由 TEASER 节点处理，这里关闭避免双重接管。
                    "enable_manual_initial_pose": PythonExpression(
                        ["'", start_local_tracking, "' == 'false'"]),
                    "publish_localization_seed": PythonExpression(
                        ["'", start_local_tracking, "' == 'true'"]),
                    "localization_seed_topic": "/fastlio_nav2/bevplace/local_tracking_seed",
                },
            ],
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="teaser_feature_relocalization_node",
            name="teaser_feature_relocalization_node",
            output="screen",
            parameters=[
                local_tracking_config,
                {
                    "session_dir": session_dir,
                    "pointcloud_topic": pointcloud_topic,
                    "map_frame": "map",
                    "odom_frame": "odom",
                    "base_frame": base_frame,
                    "lidar_frame": "imu_link",
                    "source_already_ros_frame": True,
                    # BEVPlace 负责全局召回；该节点只等待人工/BEVPlace 种子并做局部跟踪。
                    "enable_initial_global_search": False,
                    "enable_local_tracking": True,
                    "enable_manual_initial_pose": True,
                    "manual_initial_pose_topic": "/initialpose",
                    "external_initial_pose_topic": "/fastlio_nav2/bevplace/local_tracking_seed",
                    "external_initial_pose_transient_local": True,
                    "status_topic": "/fastlio_nav2/bevplace/local_tracking/status",
                    "local_submap_topic": "/fastlio_nav2/bevplace/local_tracking/local_submap",
                    "target_submap_topic": "/fastlio_nav2/bevplace/local_tracking/target_submap",
                    "aligned_submap_topic": "/fastlio_nav2/bevplace/local_tracking/aligned_submap",
                },
            ],
            condition=IfCondition(start_local_tracking),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="imu_republish_node.py",
            name="imu_republish_node",
            output="screen",
            parameters=[imu_republish_config],
            condition=IfCondition(use_imu_fusion),
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[ekf_config],
            condition=IfCondition(use_imu_fusion),
        ),
        bevplace_rviz_direct,
        nav2_lifecycle_gate,
        RegisterEventHandler(
            OnProcessExit(
                target_action=nav2_lifecycle_gate,
                on_exit=start_rviz_after_nav2,
            )
        ),
    ])
