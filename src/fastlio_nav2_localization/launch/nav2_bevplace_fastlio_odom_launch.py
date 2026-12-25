"""BEVPlace 初始定位一次 + FAST-LIO 里程计持续定位 + Nav2 导航。

定位链路：
  1. BEVPlace 全局检索 + small_gicp 验证，verifier 持续发布 map->odom。
  2. FAST-LIO 提供里程计，fastlio_odom_to_base_node 负责 odom->base_link。
  3. MID-360S 默认 synced，验证通过的纠偏也更新先验匹配变换。
     fixed 关闭行进和停靠自动纠偏，保留人工重定位。RSAIRY 默认 legacy。

与 nav2_bevplace_initial_only_launch.py 的区别只是默认值：
  FAST-LIO 用 rsairy_navigation_fastlio_odom.yaml（scan_to_map_enable=true，才会发 /Odometry），
  odom bridge 三个开关全开、base_frame=base_link、Nav2 用 base_link 版参数文件。

前提：底盘 serial_connect 必须以 publish_tf:=false 启动，否则它和 odom bridge 会同时
给 odom 挂不同 child，TF 链打架。轮速 /odom 仍可保留，只作为日志/备用，不参与定位。
底盘还必须和本 launch 用同一个 DDS 网络（见下面 dds_localhost_only）。

DDS 必须走回环（dds_localhost_only:=true，默认）：
  本机 eno1 是 100Mbps / MTU1500，ROS2 默认把所有节点间流量都发到 eno1。单帧点云
  2.2MB、10Hz、两个订阅者 ≈ 20+MB/s，链路被顶到 98%，驱动发送线程阻塞在
  sock_alloc_send_pskb 上（每帧 180ms，只能发 5.5Hz），点云比 IMU 晚约 1s，
  被 FAST-LIO 的 500ms 实时门限整帧丢弃 → 没有 /Odometry、没有 /cloud_registered_body、
  BEVPlace 报「定位点云断流」。改成 localhost-only 后点云走 lo，延时可降到 ~100ms。
  另外 lo 不是 multicast-capable，Cyclone 在 lo 上 participant index 默认只到 10 个，
  本 launch 近 20 个节点会有一半起不来（Failed to find a free participant index），
  所以要 CYCLONEDDS_URI 指向 config/cyclonedds_localhost.xml（上限 32）。
  重要：底盘 turn_on_robot 也必须带同样的 ROS_LOCALHOST_ONLY=1 + CYCLONEDDS_URI 启动，
  否则 Nav2 的 /cmd_vel 到不了底盘。需要从笔记本远程看话题时，用
  dds_localhost_only:=false 关闭（点云链路会退化）。

odom/TF 跟原生点云同频（10Hz，或驱动跟不上时的 5~6Hz），nav2_tf_max_age_sec 放宽到 0.5s。
"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def resolve_prior_mode(context):
    mode = LaunchConfiguration("prior_mode").perform(context)
    livox = os.path.basename(LaunchConfiguration("fastlio_launch").perform(context)) == "mid360_mapping.launch.py"
    if mode == "auto":
        mode = "synced" if livox else "legacy"
    if mode != "legacy" and not livox:
        raise RuntimeError("synced/fixed require fastlio_launch:=.../mid360_mapping.launch.py")
    return [SetLaunchConfiguration("prior_mode", mode)]


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    fast_lio_share = get_package_share_directory("fast_lio")
    robot_share = get_package_share_directory("fastlio_robot_description")

    initial_only_launch = os.path.join(
        share_dir, "launch", "nav2_bevplace_initial_only_launch.py"
    )

    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    fastlio_config = LaunchConfiguration("fastlio_config")
    rslidar_config = LaunchConfiguration("rslidar_config")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    # 版本选择透传（默认仍是 RSAIRY，旧命令行为不变；Livox 见 readme 1.5 节）
    robot_launch = LaunchConfiguration("robot_launch")
    fastlio_launch = LaunchConfiguration("fastlio_launch")
    odom_bridge_config = LaunchConfiguration("odom_bridge_config")
    config = LaunchConfiguration("config")
    local_tracking_config = LaunchConfiguration("local_tracking_config")
    start_imu_republish = LaunchConfiguration("start_imu_republish")
    manual_pose_search_enable = LaunchConfiguration("manual_pose_search_enable")
    source_axes_order = LaunchConfiguration("source_axes_order")
    source_axes_signs = LaunchConfiguration("source_axes_signs")
    start_nav2 = LaunchConfiguration("start_nav2")
    start_nav2_navigation = LaunchConfiguration("start_nav2_navigation")
    nav2_tf_max_age_sec = LaunchConfiguration("nav2_tf_max_age_sec")
    rviz = LaunchConfiguration("rviz")
    navigation_log_name = LaunchConfiguration("navigation_log_name")
    dds_localhost_only = LaunchConfiguration("dds_localhost_only")

    return LaunchDescription([
        # 先声明再引用：下面 SetEnvironmentVariable 的 IfCondition 会在执行到它时立即求值，
        # 若把声明放在后面会报 "launch configuration 'dds_localhost_only' does not exist"。
        DeclareLaunchArgument(
            "dds_localhost_only",
            default_value="true",
            description="DDS 只走回环（同时设 ROS_LOCALHOST_ONLY=1 和 CYCLONEDDS_URI 指向"
            "config/cyclonedds_localhost.xml）。本机 eno1 只有 100Mbps，走它会把 2.2MB 点云"
            "链路打满、FAST-LIO 因点云滞后 1s 而丢帧；lo 没有多播，XML 还要把 participant"
            "index 上限从 10 提到 120（一次 launch 就占 ~14 个，留足孤儿进程的余量）。"
            "底盘 turn_on_robot 必须同样带这两个环境变量才能收到"
            " /cmd_vel；需要远程看话题时设 false（注意：这两个变量 2026-10-30 起已是"
            " shell 全局默认，见 ~/.cleaner_dds.sh，设 false 只让 launch 不再覆盖，"
            "还得在 shell 里 unset CYCLONEDDS_URI; export ROS_LOCALHOST_ONLY=0）。",
        ),
        # 必须排在所有 Node/IncludeLaunchDescription 之前：环境变量只对之后启动的进程生效。
        # 100Mbps 的 eno1 扛不住 2.2MB×10Hz 的点云，不改这个点云必然滞后到被 FAST-LIO 丢弃。
        SetEnvironmentVariable(
            "ROS_LOCALHOST_ONLY", "1", condition=IfCondition(dds_localhost_only)
        ),
        # lo 没有多播，Cyclone 的 participant index 默认只到 10 个，本 launch 近 20 个节点
        # 会有一半报 "Failed to find a free participant index" 起不来；XML 把上限提到 32。
        SetEnvironmentVariable(
            "CYCLONEDDS_URI",
            "file://" + os.path.join(share_dir, "config", "cyclonedds_localhost.xml"),
            condition=IfCondition(dds_localhost_only),
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-08-21_16-18-40",
            description="含 BEVPlace A_all 库、全局 PCD 和 Nav2 栅格图的建图 session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([session_dir, "raycast_occupancy_grid.yaml"]),
            description="Nav2 map_server 加载的 raycast 占用栅格图。",
        ),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value=os.path.join(
                share_dir, "config", "nav2_smac_lattice_diff_params.yaml"
            ),
            description="base_link + /fastlio_nav2/odom 的 Nav2 参数文件。",
        ),
        DeclareLaunchArgument(
            "fastlio_config",
            default_value=os.path.join(
                fast_lio_share, "config", "rsairy_navigation_fastlio_odom.yaml"
            ),
            description="scan_to_map_enable=true 的 FAST-LIO 参数，5Hz 点云调过匹配精度。",
        ),
        DeclareLaunchArgument(
            "rslidar_config",
            default_value=os.path.join(
                fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation_local_avoidance.yaml"
            ),
            description="RSAIRY 直连驱动参数文件。",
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
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(share_dir, "config", "bevplace_relocalization.yaml"),
            description="BEVPlace 检索和 small_gicp verifier 参数（Livox 用 *_livox.yaml）。",
        ),
        DeclareLaunchArgument(
            "local_tracking_config",
            default_value=os.path.join(share_dir, "config", "teaser_feature_relocalization.yaml"),
            description="poses_optimized 局部跟踪参数（Livox 用 *_livox.yaml；本模式未开 TEASER）。",
        ),
        DeclareLaunchArgument(
            "start_imu_republish",
            default_value="true",
            description="是否启动 imu_republish_node。RSAIRY 必须开（FAST-LIO 读 /rslidar_imu_calibrated）；"
            "Livox 直接读 /livox/imu，必须设 false。",
        ),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        # 关键帧小球的坐标约定（只影响 RViz 显示）。
        # 用单个字符串传三轴，避免 YAML 1.1 把裸 "y" 解析成布尔 true：
        #   RSAIRY 旧图（默认，空=用节点默认 z/x/y, -1/-1/1）
        #   Livox 新图：source_axes_order:=x,y,z source_axes_signs:=1,1,1
        DeclareLaunchArgument("source_axes_order", default_value=""),
        DeclareLaunchArgument("source_axes_signs", default_value=""),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument("start_nav2_navigation", default_value="true"),
        DeclareLaunchArgument(
            "nav2_tf_max_age_sec",
            default_value="0.5",
            description="5Hz odom 下 TF 间隔 200ms，留一倍余量避免启动门控偶发超时。",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="启动 BEVPlace/Nav2 调试 RViz。",
        ),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=datetime.now().strftime("%Y-%m-%d_%H-%M-%S"),
            description="本轮导航日志的时间目录名。",
        ),
        DeclareLaunchArgument(
            "manual_pose_search_enable",
            default_value="false",
            description="测试功能：true 时 RViz /initialpose 触发 8m 内关键帧搜索+GICP 验证，"
            "而不是 verifier 直接采纳手动位姿。",
        ),

        DeclareLaunchArgument(
            "prior_mode", default_value="auto", choices=["auto", "synced", "fixed", "legacy"],
            description="MID-360S 默认 synced（方案二）；fixed 仅初始化和人工重定位（方案三）。",
        ),
        OpaqueFunction(function=resolve_prior_mode),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(initial_only_launch),
            launch_arguments={
                "session_dir": session_dir,
                "prior_mode": LaunchConfiguration("prior_mode"),
                "map": map_yaml,
                "nav2_params_file": nav2_params_file,
                "fastlio_config": fastlio_config,
                "rslidar_config": rslidar_config,
                "robot_launch": robot_launch,
                "fastlio_launch": fastlio_launch,
                "odom_bridge_config": odom_bridge_config,
                "config": config,
                "local_tracking_config": local_tracking_config,
                "source_axes_order": source_axes_order,
                "source_axes_signs": source_axes_signs,
                "pointcloud_topic": pointcloud_topic,
                # odom->base_link 由 FAST-LIO bridge 发布。
                "odom_bridge_enable_odom_input": "true",
                "odom_bridge_publish_tf": "true",
                "odom_bridge_publish_odom": "true",
                "base_frame": "base_link",
                # 高度裁剪参考帧必须用 base_link，不能用 base_footprint：
                # 本模式 odom->base_link 由 bridge 动态发布，而 URDF 里 base_footprint->base_link
                # 是静态父级，base_link 有了两个父之后 tf2 只保留动态那条，base_footprint 变成
                # 孤立帧（tf 树里根本没有它），过滤节点会一直报「等待 TF base_footprint<-imu_link」，
                # 一个障碍点都发不出来。URDF 里 base_footprint_to_base_link 的 origin 是 0 0 0，
                # 两个帧本来就重合，换成 base_link 后高度带的物理含义不变。
                "local_obstacle_height_reference_frame": "base_link",
                "local_obstacle_min_height": "0.45",
                "local_obstacle_max_height": "0.60",
                # 不用 TEASER 局部跟踪，也不用轮速/IMU 的 EKF。
                "start_local_tracking": "false",
                "manual_pose_search_enable": manual_pose_search_enable,
                "use_imu_fusion": "false",
                # 但 imu_republish 必须开：方案1（2026-11-07）之后 FAST-LIO 的
                # common.imu_topic 指向它发的 /rslidar_imu_calibrated（已减 yaw 陀螺零偏）。
                # 不开的话 FAST-LIO 一帧 IMU 都收不到 → 没有 /Odometry → 整条定位断掉。
                "start_imu_republish": start_imu_republish,
                "start_nav2": start_nav2,
                "start_nav2_navigation": start_nav2_navigation,
                "nav2_tf_max_age_sec": nav2_tf_max_age_sec,
                "bevplace_rviz": rviz,
                "navigation_log_name": navigation_log_name,
            }.items(),
        ),
    ])
