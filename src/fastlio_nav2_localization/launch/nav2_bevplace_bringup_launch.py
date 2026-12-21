"""RSAIRY/FAST-LIO + BEVPlace++ A_all + Nav2 一键导航链路。"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    package_prefix = get_package_prefix("fastlio_nav2_localization")
    workspace_root = os.path.dirname(os.path.dirname(package_prefix))
    robot_share = get_package_share_directory("fastlio_robot_description")
    fast_lio_share = get_package_share_directory("fast_lio")

    base_bringup = os.path.join(share_dir, "launch", "nav2_teaser_bringup_launch.py")
    config = LaunchConfiguration("config")
    local_tracking_config = LaunchConfiguration("local_tracking_config")
    source_axes_order = LaunchConfiguration("source_axes_order")
    source_axes_signs = LaunchConfiguration("source_axes_signs")
    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    lattice_filepath = LaunchConfiguration("lattice_filepath")
    # 透传给 nav2_teaser_bringup 的版本选择参数（默认仍是 RSAIRY，旧命令行为不变）。
    robot_launch = LaunchConfiguration("robot_launch")
    fastlio_launch = LaunchConfiguration("fastlio_launch")
    odom_bridge_config = LaunchConfiguration("odom_bridge_config")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    teaser_cloud_qos_reliable = LaunchConfiguration("teaser_cloud_qos_reliable")
    bevplace_python = LaunchConfiguration("bevplace_python")
    bevplace_start_delay_sec = LaunchConfiguration("bevplace_start_delay_sec")
    checkpoint = LaunchConfiguration("checkpoint")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_nav2 = LaunchConfiguration("start_nav2")
    start_nav2_navigation = LaunchConfiguration("start_nav2_navigation")
    nav2_tf_wait_timeout_sec = LaunchConfiguration("nav2_tf_wait_timeout_sec")
    nav2_tf_stable_samples = LaunchConfiguration("nav2_tf_stable_samples")
    nav2_tf_max_age_sec = LaunchConfiguration("nav2_tf_max_age_sec")
    start_local_tracking = LaunchConfiguration("start_local_tracking")
    manual_pose_search_enable = LaunchConfiguration("manual_pose_search_enable")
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

    # RViz 直接启动，不等 Nav2 lifecycle / BEVPlace 初始定位：避免 BEVPlace 找不到初始
    # 位置时 RViz 迟迟不出现、看不到现场点云/地图状态。发送 Goal 仍应等 Nav2 active 之后。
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
        condition=IfCondition(bevplace_rviz),
    )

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
        DeclareLaunchArgument(
            "pointcloud_topic",
            default_value="/cloud_registered_imu_raw",
            description="定位点云输入。方案一默认用原始 /rslidar_points 转 ROS 轴后的稳定云"
            "（不经过 FAST-LIO IMU 去畸变，静止零漂移）；如需回退去畸变云用 pointcloud_topic:=/cloud_registered_imu。",
        ),
        DeclareLaunchArgument(
            "teaser_cloud_qos_reliable",
            default_value="false",
            description="TEASER 点云订阅可靠性。默认点云 /cloud_registered_imu_raw 由 raw 节点以 "
            "BEST_EFFORT 发布，故默认 false；把 pointcloud_topic 换成 /cloud_registered_imu 等 "
            "RELIABLE 发布端时也建议显式设 true。BEST_EFFORT 订阅同样能接收 RELIABLE 发布端。",
        ),
        DeclareLaunchArgument(
            "bevplace_python",
            default_value=os.path.join(workspace_root, ".venv", "bevplace", "bin", "python"),
            description="包含 CUDA PyTorch、rclpy 的 Python。",
        ),
        DeclareLaunchArgument(
            "bevplace_start_delay_sec",
            default_value="0.0",
            description="BEVPlace Python 节点延迟启动秒数。此前设为 90s 是为避开启动期内存尖峰，"
            "但那次崩溃实为 local-search 形状 bug（已修复），且 90s > nav2_tf_wait_timeout_sec(60s) "
            "会让 wait_for_tf_ready 先超时退出、Nav2 导航栈起不来。故默认立即启动。",
        ),
        DeclareLaunchArgument(
            "checkpoint",
            default_value=os.path.join(workspace_root, "CNN_weight", "model_best.pth.tar"),
            description="BEVPlace++ 模型权重。",
        ),
        DeclareLaunchArgument(
            "robot_launch",
            default_value=os.path.join(robot_share, "launch", "robot_state_publisher_launch.py"),
            description="机器人 URDF/TF 启动文件。Livox 用 mid360_robot_state_publisher_launch.py。",
        ),
        DeclareLaunchArgument(
            "fastlio_launch",
            default_value=os.path.join(fast_lio_share, "launch", "rsairy_mapping.launch.py"),
            description="FAST-LIO（含驱动）启动文件。Livox 用 mid360_mapping.launch.py。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_config",
            default_value=os.path.join(share_dir, "config", "fastlio_odom_bridge.yaml"),
            description="FAST-LIO → base_link 的轴向/外参配置。Livox 用 fastlio_odom_bridge_mid360.yaml。",
        ),
        # 关键帧小球的坐标约定（只影响 RViz 显示）。
        # 用单个字符串传三轴，避免 YAML 1.1 把裸 "y" 解析成布尔 true：
        #   RSAIRY 旧图（默认，空=用节点默认 z/x/y, -1/-1/1）
        #   Livox 新图：source_axes_order:=x,y,z source_axes_signs:=1,1,1
        DeclareLaunchArgument("source_axes_order", default_value=""),
        DeclareLaunchArgument("source_axes_signs", default_value=""),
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
        DeclareLaunchArgument(
            "manual_pose_search_enable",
            default_value="false",
            description="测试功能：true 时 RViz /initialpose 不再被 verifier 直接采纳，"
            "而由 BEVPlace 节点以手动位姿为圆心做局部关键帧检索 + small_gicp 验证。",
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
                "local_obstacle_input_topic": pointcloud_topic,
                "robot_launch": robot_launch,
                "fastlio_launch": fastlio_launch,
                "odom_bridge_config": odom_bridge_config,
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
        # 原始 RSAIRY /rslidar_points 转 ROS 轴，产出 /cloud_registered_imu_raw 供定位使用。
        # 不经过 FAST-LIO IMU 去畸变，静止时零漂移；是方案一消除定位漂移的关键一环。
        Node(
            package="fastlio_nav2_localization",
            executable="raw_rslidar_to_ros_cloud.py",
            name="raw_rslidar_to_ros_cloud",
            output="screen",
            parameters=[{
                "input_cloud_topic": "/rslidar_points",
                "output_cloud_topic": "/cloud_registered_imu_raw",
                "output_frame_id": "imu_link",
                "point_filter_num": 2,
                # 驱动配置 use_lidar_clock=false，stamp 已经是扫描起始时刻的 ROS 时间。
                # 直接透传：BEVPlace 按 stamp 查 TF 才能配到点云内容真正对应的 odom。
                # 重打成 now 会把「内容 2s 旧」伪装成「刚采到」，下游 frame_age 永远健康、
                # TF 查询全部“精确命中”但时刻是错的，运动时误差 = 速度 × 延迟。
                # 只有雷达时钟重新脱离 ROS 域时才需要设回 True。
                "restamp_with_ros_time": False,
            }],
            condition=IfCondition(start_fastlio),
        ),
        TimerAction(
            period=bevplace_start_delay_sec,
            actions=[
                Node(
                    package="fastlio_nav2_localization",
                    executable="bevplace_relocalization_node.py",
                    name="bevplace_relocalization_node",
                    prefix=bevplace_python,
                    output="screen",
                    # 崩溃自动拉起（原因见 nav2_bevplace_initial_only_launch.py 同一节点处）。
                    respawn=True,
                    respawn_delay=2.0,
                    parameters=[
                        config,
                        {
                            "session_dir": session_dir,
                            "checkpoint": ParameterValue(checkpoint, value_type=str),
                            "pointcloud_topic": pointcloud_topic,
                            "publish_map_to_odom": False,
                            "allow_unverified_publish": False,
                            "auto_retry_until_localized": True,
                            # 方案一/方案二都保持 True：
                            #   方案一 (无 TEASER)：accept 后不设 localization_finished，持续按运动触发重新全局定位来纠偏。
                            #   方案二 (TEASER)：等待 TEASER 局部跟踪接管后再休眠。
                            "require_local_tracking_accept": True,
                            "enable_manual_pose_search": ParameterValue(
                                PythonExpression(["'", manual_pose_search_enable, "' == 'true'"]),
                                value_type=bool),
                            "local_tracking_status_topic": "/fastlio_nav2/bevplace/local_tracking/status",
                        },
                    ],
                ),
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
                    # 两个方案都由 verifier 直接发布 map->odom 完成「第一次定位」（全局匹配通过即出车）。
                    # 方案二 (start_local_tracking=true) 额外发种子给 TEASER，TEASER accept 后 verifier
                    # 通过 local_tracking_status_topic 收到接管信号、停发 map->odom，交棒给 TEASER。
                    "publish_map_to_odom": True,
                    # 方案一 (无 TEASER)：verifier 直接发布 map->odom，也由它处理 RViz 手动初值
                    #   （/initialpose）。方案二 (TEASER)：手动初值由 TEASER 节点处理，这里关闭避免双重接管。
                    # manual_pose_search_enable=true 时关闭直接采纳，改由 BEVPlace 节点做局部检索+验证。
                    "enable_manual_initial_pose": ParameterValue(
                        PythonExpression([
                            "'", start_local_tracking, "' == 'false' and '",
                            manual_pose_search_enable, "' != 'true'",
                        ]),
                        value_type=bool),
                    "publish_localization_seed": ParameterValue(
                        PythonExpression(["'", start_local_tracking, "' == 'true'"]),
                        value_type=bool),
                    "localization_seed_topic": "/fastlio_nav2/bevplace/local_tracking_seed",
                    # TEASER 的 status 主题，用于 verifier 判定交棒时机。
                    "local_tracking_status_topic": "/fastlio_nav2/bevplace/local_tracking/status",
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
                    "cloud_qos_reliable": ParameterValue(
                        teaser_cloud_qos_reliable, value_type=bool),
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
                    # 关键帧可视化改由独立 keyframe_marker_node 发布，避免同 topic 双发。
                    "publish_keyframe_markers": False,
                },
            ],
            condition=IfCondition(start_local_tracking),
        ),
        # 独立的关键帧可视化节点：只读 poses_optimized.txt 画小球，不加载 PCD。
        # 无条件启动，方案一（无 TEASER）和方案二（有 TEASER）都能在 RViz 看到关键帧；
        # TEASER 自身的 publish_keyframe_markers 已在上面关闭，避免同 topic 重复发布。
        Node(
            package="fastlio_nav2_localization",
            executable="keyframe_marker_node",
            name="keyframe_marker_node",
            output="screen",
            parameters=[{
                "session_dir": session_dir,
                "map_frame": "map",
                "source_axes_order": ParameterValue(source_axes_order, value_type=str),
                "source_axes_signs": ParameterValue(source_axes_signs, value_type=str),
                # 轴换算在上面的 launch 参数里传，用 ParameterValue(value_type=str) 避免
                # 裸字符串 "y" 被 YAML 解析成布尔 true 导致类型冲突。
            }],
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
    ])
