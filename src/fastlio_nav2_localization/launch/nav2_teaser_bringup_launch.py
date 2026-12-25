import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    nav2_share = get_package_share_directory("nav2_bringup")
    robot_share = get_package_share_directory("fastlio_robot_description")
    fast_lio_share = get_package_share_directory("fast_lio")
    backend_share = get_package_share_directory("fastlio_loop_backend")

    default_session_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share_dir)))),
        "mapping_sessions", "2026-07-18_14-39-09",
    )
    default_odom_bridge_config = os.path.join(share_dir, "config", "fastlio_odom_bridge.yaml")
    default_local_obstacle_filter_config = os.path.join(
        share_dir, "config", "local_obstacle_cloud_filter.yaml"
    )
    default_cmd_vel_safety_stop_config = os.path.join(
        share_dir, "config", "cmd_vel_safety_stop.yaml"
    )
    default_teaser_config = os.path.join(share_dir, "config", "teaser_feature_relocalization.yaml")
    # 默认使用差速小车的 Smac Lattice；保留 nav2_teaser_params.yaml 供需要 Navfn 回退时显式指定。
    default_nav2_params = os.path.join(share_dir, "config", "nav2_smac_lattice_diff_params.yaml")
    default_lattice_filepath = os.path.join(
        share_dir,
        "config",
        "lattice",
        "5cm_resolution",
        "0.5m_turning_radius",
        "diff",
        "output.json",
    )
    default_nav_to_pose_bt_xml = os.path.join(
        share_dir, "behavior_trees", "navigate_to_pose_lattice_with_controller_reset.xml"
    )
    default_rviz_config = os.path.join(share_dir, "rviz", "fastlio_nav2_teaser_nav2.rviz")
    default_robot_launch = os.path.join(robot_share, "launch", "robot_state_publisher_launch.py")
    default_fastlio_launch = os.path.join(fast_lio_share, "launch", "rsairy_mapping.launch.py")
    default_rslidar_config = os.path.join(
        fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation_local_avoidance.yaml"
    )
    default_fastlio_config = os.path.join(
        fast_lio_share, "config", "rsairy_navigation_local_avoidance.yaml"
    )
    default_runtime_logger_config = os.path.join(
        backend_share, "config", "fastlio_runtime_logger_rsairy.yaml"
    )
    default_navigation_log_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    nav2_navigation_launch = os.path.join(nav2_share, "launch", "navigation_launch.py")

    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    lattice_filepath = LaunchConfiguration("lattice_filepath")
    nav_to_pose_bt_xml = LaunchConfiguration("nav_to_pose_bt_xml")
    odom_bridge_config = LaunchConfiguration("odom_bridge_config")
    local_obstacle_filter_config = LaunchConfiguration("local_obstacle_filter_config")
    teaser_config = LaunchConfiguration("teaser_config")
    robot_launch = LaunchConfiguration("robot_launch")
    fastlio_launch = LaunchConfiguration("fastlio_launch")
    rslidar_config = LaunchConfiguration("rslidar_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    fastlio_odom_topic = LaunchConfiguration("fastlio_odom_topic")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    imu_frame = LaunchConfiguration("imu_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    base_to_imu_source = LaunchConfiguration("base_to_imu_source")
    republish_body_cloud = LaunchConfiguration("republish_body_cloud")
    source_already_ros_frame = LaunchConfiguration("source_already_ros_frame")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    aux_output = LaunchConfiguration("aux_output")
    teaser_output = LaunchConfiguration("teaser_output")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    start_robot_description = LaunchConfiguration("start_robot_description")
    preview_identity_robot_tf = LaunchConfiguration("preview_identity_robot_tf")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_odom_bridge = LaunchConfiguration("start_odom_bridge")
    odom_bridge_enable_odom_input = LaunchConfiguration("odom_bridge_enable_odom_input")
    odom_bridge_publish_tf = LaunchConfiguration("odom_bridge_publish_tf")
    odom_bridge_publish_odom = LaunchConfiguration("odom_bridge_publish_odom")
    odom_bridge_output_odom_topic = LaunchConfiguration("odom_bridge_output_odom_topic")
    start_teaser = LaunchConfiguration("start_teaser")
    start_nav2 = LaunchConfiguration("start_nav2")
    start_nav2_navigation = LaunchConfiguration("start_nav2_navigation")
    # 同时启用 map_server 和导航时才启动 Nav2 navigation/controller/planner 等
    start_nav2_navigation_expr = PythonExpression([
        "'", start_nav2, "' == 'true' and '", start_nav2_navigation, "' == 'true'",
    ])
    start_local_obstacle_filter = LaunchConfiguration("start_local_obstacle_filter")
    local_obstacle_input_topic = LaunchConfiguration("local_obstacle_input_topic")
    local_obstacle_height_reference_frame = LaunchConfiguration(
        "local_obstacle_height_reference_frame"
    )
    local_obstacle_min_height = LaunchConfiguration("local_obstacle_min_height")
    local_obstacle_max_height = LaunchConfiguration("local_obstacle_max_height")
    start_cmd_vel_safety_stop = LaunchConfiguration("start_cmd_vel_safety_stop")
    cmd_vel_safety_stop_config = LaunchConfiguration("cmd_vel_safety_stop_config")
    nav2_tf_wait_timeout_sec = LaunchConfiguration("nav2_tf_wait_timeout_sec")
    nav2_tf_stable_samples = LaunchConfiguration("nav2_tf_stable_samples")
    nav2_tf_max_age_sec = LaunchConfiguration("nav2_tf_max_age_sec")
    enable_fastlio_runtime_logger = LaunchConfiguration("enable_fastlio_runtime_logger")
    runtime_logger_config = LaunchConfiguration("runtime_logger_config")
    enable_memory_watchdog = LaunchConfiguration("enable_memory_watchdog")
    memory_watchdog_rss_limit_action = LaunchConfiguration("memory_watchdog_rss_limit_action")
    memory_watchdog_rss_limit_mb = LaunchConfiguration("memory_watchdog_rss_limit_mb")
    memory_watchdog_rss_limit_hard_mb = LaunchConfiguration("memory_watchdog_rss_limit_hard_mb")
    navigation_log_name = LaunchConfiguration("navigation_log_name")
    navigation_log_dir = PathJoinSubstitution([session_dir, "导航log", navigation_log_name])

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    # 运行时按 package share 解析运动原语，避免依赖 /opt/ros 或具体工作空间路径。
    configured_nav2_params = RewrittenYaml(
        source_file=nav2_params_file,
        param_rewrites={
            "lattice_filepath": lattice_filepath,
            "default_nav_to_pose_bt_xml": nav_to_pose_bt_xml,
        },
        convert_types=True,
    )

    nav2_navigation_action = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_navigation_launch),
        launch_arguments={
            "namespace": "",
            "use_sim_time": use_sim_time,
            "autostart": autostart,
            "params_file": configured_nav2_params,
            "use_composition": "False",
            "use_respawn": use_respawn,
            "container_name": "nav2_container",
            "log_level": log_level,
        }.items(),
        condition=IfCondition(start_nav2_navigation_expr),
    )
    nav2_tf_gate = Node(
        package="fastlio_nav2_localization",
        executable="wait_for_tf_ready_node.py",
        name="wait_for_nav2_tf_ready",
        output="screen",
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "global_frame": map_frame,
                "parent_frame": odom_frame,
                "child_frame": base_frame,
                "timeout_sec": ParameterValue(nav2_tf_wait_timeout_sec, value_type=float),
                "stable_samples": ParameterValue(nav2_tf_stable_samples, value_type=int),
                "max_age_sec": ParameterValue(nav2_tf_max_age_sec, value_type=float),
                "required_file": lattice_filepath,
            }
        ],
        remappings=remappings,
        condition=IfCondition(start_nav2_navigation_expr),
    )
    nav2_lifecycle_gate = Node(
        package="fastlio_nav2_localization",
        executable="wait_for_nav2_lifecycle_ready_node.py",
        name="wait_for_nav2_lifecycle_ready",
        output="screen",
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(start_nav2_navigation_expr),
    )
    nav2_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="fastlio_nav2_teaser_nav2_rviz",
        arguments=["-d", rviz_config],
        output=aux_output,
        additional_env={
            "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
            "LIBGL_ALWAYS_SOFTWARE": "0",
            "OGRE_RTT_MODE": "FBO",
        },
        condition=IfCondition(rviz),
    )

    def start_navigation_after_tf(event, _context):
        if event.returncode == 0:
            return [
                LogInfo(msg="map/odom -> base TF 链已稳定，开始启动 Nav2 navigation。"),
                nav2_navigation_action,
                nav2_lifecycle_gate,
            ]
        return [LogInfo(msg="[ERROR] 导航前置检查失败，已阻止 Nav2 navigation 启动；请检查 TF 和 lattice 文件。")]

    def start_rviz_after_nav2(event, _context):
        if event.returncode == 0:
            return [LogInfo(msg="Nav2 已全部 active，现可安全发送 Goal。")]
        return [LogInfo(msg="[ERROR] Nav2 未全部进入 active。")]

    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),

        DeclareLaunchArgument(
            "session_dir",
            default_value=default_session_dir,
            description="包含 poses_optimized.txt、keyframes、red_yellow_removed_map.pcd 和 Nav2 高程静态图的建图 session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([session_dir, "raycast_occupancy_grid.yaml"]),
            description="Nav2 map_server 加载的 raycast 占用栅格图 yaml。",
        ),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value=default_nav2_params,
            description="不启动 AMCL、由 TEASER 发布 map->odom 的 Nav2 参数文件；默认使用差速 Smac Lattice。",
        ),
        DeclareLaunchArgument(
            "lattice_filepath",
            default_value=default_lattice_filepath,
            description="Smac Lattice 差速运动原语；默认从 fastlio_nav2_localization 的 package share 解析。",
        ),
        DeclareLaunchArgument(
            "nav_to_pose_bt_xml",
            default_value=default_nav_to_pose_bt_xml,
            description="默认差速 Smac Lattice 定点导航行为树；其中 planner_id 固定为 Lattice。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_config",
            default_value=default_odom_bridge_config,
            description="FAST-LIO odom -> base_link 桥接参数文件。",
        ),
        DeclareLaunchArgument(
            "local_obstacle_filter_config",
            default_value=default_local_obstacle_filter_config,
            description="去畸变点云高度/距离/体素过滤参数文件。",
        ),
        DeclareLaunchArgument(
            "teaser_config",
            default_value=default_teaser_config,
            description="TEASER++/GICP 重定位参数文件。",
        ),
        DeclareLaunchArgument("robot_launch", default_value=default_robot_launch, description="机器人 URDF/TF 启动文件。"),
        DeclareLaunchArgument("fastlio_launch", default_value=default_fastlio_launch, description="RSAIRY 原生 PointCloud2 + IMU 直连 FAST-LIO 启动文件。"),
        DeclareLaunchArgument("rslidar_config", default_value=default_rslidar_config, description="RSAIRY 直连导航驱动参数文件。"),
        DeclareLaunchArgument("fastlio_config", default_value=default_fastlio_config, description="RSAIRY 原生点云 FAST-LIO 参数文件。"),
        DeclareLaunchArgument("fastlio_odom_topic", default_value="/Odometry"),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("imu_frame", default_value="imu_link"),
        DeclareLaunchArgument("lidar_frame", default_value="imu_link"),
        DeclareLaunchArgument("base_to_imu_source", default_value="tf"),
        DeclareLaunchArgument("republish_body_cloud", default_value="true"),
        DeclareLaunchArgument("source_already_ros_frame", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_respawn", default_value="false"),
        DeclareLaunchArgument("log_level", default_value="warn"),
        DeclareLaunchArgument(
            "aux_output",
            default_value="log",
            description="辅助节点输出位置。默认 log 保持终端干净；调试驱动/Nav2 时可设为 screen。",
        ),
        DeclareLaunchArgument(
            "teaser_output",
            default_value="screen",
            description="TEASER 定位节点输出位置。默认 screen 只打印精简定位状态。",
        ),
        DeclareLaunchArgument("rviz", default_value="true", description="启动带 /initialpose 和 Nav2 Goal 工具的 RViz。"),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz_config, description="RViz 配置。"),
        DeclareLaunchArgument("start_robot_description", default_value="true", description="启动 robot_state_publisher 发布车体模型和静态 TF。"),
        DeclareLaunchArgument(
            "preview_identity_robot_tf",
            default_value="false",
            description="仅用于 RViz 车模诊断：临时发布 identity map->odom 和 odom->base_link；正式导航保持 false。",
        ),
        DeclareLaunchArgument("start_fastlio", default_value="true", description="启动 RSAIRY 驱动和原生点云直连 FAST-LIO。"),
        DeclareLaunchArgument(
            "start_odom_bridge",
            default_value="true",
            description="启动 FAST-LIO odom/点云桥接；轮速 odom 模式下可只保留点云转发。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_enable_odom_input",
            default_value="true",
            description="是否订阅 FAST-LIO /Odometry。轮速 odom 模式设为 false。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_publish_tf",
            default_value="true",
            description="是否由桥接节点发布 odom->base_link。轮速 odom 模式设为 false。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_publish_odom",
            default_value="true",
            description="是否由桥接节点发布 /fastlio_nav2/odom。轮速 odom 模式设为 false。",
        ),
        DeclareLaunchArgument("odom_bridge_output_odom_topic", default_value="/fastlio_nav2/odom"),
        DeclareLaunchArgument("start_teaser", default_value="true", description="启动 TEASER++/GICP 定位后端。"),
        DeclareLaunchArgument("start_nav2", default_value="true", description="启动 Nav2 map_server 和 lifecycle 管理。"),
        DeclareLaunchArgument(
            "start_nav2_navigation",
            default_value="true",
            description="在 map_server 基础上额外启动 Nav2 navigation 全栈。设为 false 可仅保留栅格地图。",
        ),
        DeclareLaunchArgument(
            "start_local_obstacle_filter",
            default_value="true",
            description="启动去畸变点云到 VoxelLayer 的障碍/清障双点云过滤。",
        ),
        DeclareLaunchArgument(
            "local_obstacle_input_topic",
            default_value="/cloud_registered_imu",
            description="局部避障输入，应使用 FAST-LIO 去畸变并完成 ROS 轴转换的点云。",
        ),
        DeclareLaunchArgument(
            "local_obstacle_height_reference_frame",
            default_value="base_link",
            description="高度裁剪参考帧；轮速模式覆盖为 base_footprint。",
        ),
        DeclareLaunchArgument("local_obstacle_min_height", default_value="0.45"),
        DeclareLaunchArgument("local_obstacle_max_height", default_value="0.56"),
        DeclareLaunchArgument(
            "start_cmd_vel_safety_stop",
            default_value="false",
            description=(
                "控制层安全停节点（障碍距离刹线速度）。遇障处理已移到 RPP 控制器内部，"
                "默认不启动；底盘失联刹车由 turn_on_robot 的 cmd_vel 看门狗负责。"
                "仅在需要旧行为时设为 true（此时底盘要指向 /cmd_vel_safe）。"
            ),
        ),
        DeclareLaunchArgument(
            "cmd_vel_safety_stop_config",
            default_value=default_cmd_vel_safety_stop_config,
            description="控制层安全停参数文件（硬停/减速距离、话题、机器人帧）。",
        ),
        DeclareLaunchArgument(
            "nav2_tf_wait_timeout_sec",
            default_value="60.0",
            description="等待 map/odom->base 完整 TF 链的最长时间；超时后不启动 Nav2 navigation。",
        ),
        DeclareLaunchArgument(
            "nav2_tf_stable_samples",
            default_value="5",
            description="TF 连续有效多少次后才启动 Nav2，避免刚出现一帧就触发生命周期竞争。",
        ),
        DeclareLaunchArgument(
            "nav2_tf_max_age_sec",
            default_value="0.3",
            description="启动门控允许的最大动态 TF age，与 local costmap transform_tolerance 对齐。",
        ),
        DeclareLaunchArgument(
            "enable_fastlio_runtime_logger",
            default_value="true",
            description="FAST-LIO 存在时记录每帧 odom、时序和配准质量。",
        ),
        DeclareLaunchArgument(
            "runtime_logger_config",
            default_value=default_runtime_logger_config,
            description="FAST-LIO runtime logger 参数文件。",
        ),
        DeclareLaunchArgument(
            "enable_memory_watchdog",
            default_value="true",
            description="记录系统内存/进程 RSS 到导航log，内存告急时报警（可选硬上限重启）。",
        ),
        DeclareLaunchArgument(
            "memory_watchdog_rss_limit_action",
            default_value="true",
            description=(
                "看门狗是否主动回收超硬上限的进程（默认开启，只对 rss_limit_targets 里的雷达驱动"
                "生效；驱动声明里已有 respawn，几秒后自愈）。目的：抢在内核 global_oom 随机杀进程前"
                "把「有泄漏且能自愈」的那个交出去。要看纯观察行为就设 false。"
            ),
        ),
        DeclareLaunchArgument(
            "memory_watchdog_rss_limit_mb",
            default_value="1400.0",
            description=(
                "内存回收阈值（MB）。只对 rss_limit_targets 里按进程名匹配的进程生效，"
                "且要「泄漏检测也判定它在持续增长」才动手——避免稳态占用本来就高于该值的进程"
                "被「回收→重启→又超限」反复折腾。"
            ),
        ),
        DeclareLaunchArgument(
            "memory_watchdog_rss_limit_hard_mb",
            default_value="2200.0",
            description=(
                "绝对兜底上限（MB），不看泄漏判定。涨到这里已逼近内核 global_oom 的动手区间"
                "（实测 2.91GB 被杀），再等泄漏窗口攒证据就来不及了。"
            ),
        ),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=default_navigation_log_name,
            description="当前地图下导航日志的时间目录名。",
        ),

        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(robot_launch),
                    launch_arguments={
                        "rviz": "false",
                        "use_sim_time": use_sim_time,
                        "output": aux_output,
                    }.items(),
                ),
            ],
            scoped=True,
            condition=IfCondition(start_robot_description),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="preview_identity_map_to_odom",
            arguments=["--frame-id", map_frame, "--child-frame-id", odom_frame],
            condition=IfCondition(preview_identity_robot_tf),
            output=aux_output,
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="preview_identity_odom_to_base",
            arguments=["--frame-id", odom_frame, "--child-frame-id", base_frame],
            condition=IfCondition(preview_identity_robot_tf),
            output=aux_output,
        ),
        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(fastlio_launch),
                    launch_arguments={
                        "rslidar_config": rslidar_config,
                        "fastlio_config": fastlio_config,
                        "prior_mode": LaunchConfiguration("prior_mode", default="legacy"),
                        "prior_session_dir": session_dir,
                        "start_rslidar": "true",
                        "rviz": "false",
                        "output": aux_output,
                        "use_sim_time": use_sim_time,
                        # 导航总 launch 负责 runtime logger，子 launch 只负责雷达与 FAST-LIO。
                        "enable_runtime_logger": "false",
                        "output_dir": navigation_log_dir,
                    }.items(),
                ),
            ],
            scoped=True,
            condition=IfCondition(start_fastlio),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="fastlio_runtime_logger_node",
            name="fastlio_runtime_logger_node",
            output=aux_output,
            parameters=[
                runtime_logger_config,
                {
                    # output_dir 优先级最高，最终目录为 <当前地图>/导航log/<时间>/log/。
                    "output_dir": navigation_log_dir,
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                },
            ],
            condition=IfCondition(PythonExpression([
                "'", start_fastlio, "'.lower() in ['true', '1'] and '",
                enable_fastlio_runtime_logger, "'.lower() in ['true', '1']",
            ])),
        ),
        # 系统内存看门狗：Jetson 7.4GB 内存，雷达驱动/FAST-LIO 涨到几 GB 时内核 OOM
        # 会挑 RSS 最大的进程杀掉（实测杀掉 rslidar_sdk_node，点云断流 → 定位停摆）。
        # 每 2s 记录 MemAvailable/swap/各进程 RSS 到 <导航log>/log/system_memory.csv，
        # 事后看增长曲线定位是谁在漏。
        # 默认开启「主动回收」：驱动线程里实测到 +324MB/30s 的无界增长（涨到 2.9GB 被内核杀），
        # 而驱动声明已有 respawn，所以在「涨到 memory_watchdog_rss_limit_mb（默认 1400MB）且
        # 泄漏检测判定它在涨」或「涨到 memory_watchdog_rss_limit_hard_mb（默认 2200MB）绝对兜底」
        # 时由看门狗先 SIGTERM 掉它、几秒后自愈，避免内核 global_oom 连带杀掉 map_server /
        # lifecycle_manager 等关键节点。只报警不处置：memory_watchdog_rss_limit_action:=false。
        Node(
            package="fastlio_nav2_localization",
            executable="system_memory_watchdog.py",
            name="system_memory_watchdog",
            output=aux_output,
            parameters=[
                {
                    "output_dir": navigation_log_dir,
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "rss_limit_action": ParameterValue(
                        memory_watchdog_rss_limit_action, value_type=bool
                    ),
                    "rss_limit_mb": ParameterValue(
                        memory_watchdog_rss_limit_mb, value_type=float
                    ),
                    "rss_limit_hard_mb": ParameterValue(
                        memory_watchdog_rss_limit_hard_mb, value_type=float
                    ),
                }
            ],
            condition=IfCondition(PythonExpression([
                "'", enable_memory_watchdog, "'.lower() in ['true', '1']",
            ])),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="fastlio_odom_to_base_node",
            name="fastlio_odom_to_base_node",
            output=aux_output,
            parameters=[
                odom_bridge_config,
                {
                    "fastlio_odom_topic": fastlio_odom_topic,
                    "odom_frame": odom_frame,
                    "base_frame": base_frame,
                    "imu_frame": imu_frame,
                    "base_to_imu_source": base_to_imu_source,
                    "enable_odom_input": ParameterValue(odom_bridge_enable_odom_input, value_type=bool),
                    "publish_tf": ParameterValue(odom_bridge_publish_tf, value_type=bool),
                    "publish_odom": ParameterValue(odom_bridge_publish_odom, value_type=bool),
                    "output_odom_topic": odom_bridge_output_odom_topic,
                    "republish_body_cloud": ParameterValue(republish_body_cloud, value_type=bool),
                },
            ],
            condition=IfCondition(start_odom_bridge),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="local_obstacle_cloud_filter_node",
            name="local_obstacle_cloud_filter_node",
            output=aux_output,
            parameters=[
                local_obstacle_filter_config,
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "input_topic": local_obstacle_input_topic,
                    "height_reference_frame": local_obstacle_height_reference_frame,
                    "min_obstacle_height": ParameterValue(
                        local_obstacle_min_height, value_type=float
                    ),
                    "max_obstacle_height": ParameterValue(
                        local_obstacle_max_height, value_type=float
                    ),
                },
            ],
            condition=IfCondition(start_local_obstacle_filter),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="cmd_vel_safety_stop_node",
            name="cmd_vel_safety_stop_node",
            output=aux_output,
            parameters=[
                cmd_vel_safety_stop_config,
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "robot_frame": base_frame,
                },
            ],
            condition=IfCondition(start_cmd_vel_safety_stop),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="teaser_feature_relocalization_node",
            name="teaser_feature_relocalization_node",
            output=teaser_output,
            parameters=[
                teaser_config,
                {
                    "session_dir": session_dir,
                    "pointcloud_topic": pointcloud_topic,
                    "map_frame": map_frame,
                    "odom_frame": odom_frame,
                    "base_frame": base_frame,
                    "lidar_frame": lidar_frame,
                    "enable_manual_initial_pose": True,
                    "manual_initial_pose_topic": "/initialpose",
                    "source_already_ros_frame": ParameterValue(source_already_ros_frame, value_type=bool),
                    # RViz 使用这组通用话题直接观察 TEASER 匹配过程。
                    "local_submap_topic": "/fastlio_nav2/local_submap",
                    "target_submap_topic": "/fastlio_nav2/target_submap",
                    "aligned_submap_topic": "/fastlio_nav2/aligned_submap",
                },
            ],
            condition=IfCondition(start_teaser),
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output=aux_output,
            parameters=[
                nav2_params_file,
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "yaml_filename": ParameterValue(map_yaml, value_type=str),
                },
            ],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
            condition=IfCondition(start_nav2),
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output=aux_output,
            parameters=[
                {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                {"autostart": ParameterValue(autostart, value_type=bool)},
                {"node_names": ["map_server"]},
            ],
            arguments=["--ros-args", "--log-level", log_level],
            condition=IfCondition(start_nav2),
        ),
        # RViz 直接启动，不依赖 Nav2 lifecycle
        nav2_rviz,
        nav2_tf_gate,
        RegisterEventHandler(
            OnProcessExit(
                target_action=nav2_tf_gate,
                on_exit=start_navigation_after_tf,
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=nav2_lifecycle_gate,
                on_exit=start_rviz_after_nav2,
            )
        ),
    ])
