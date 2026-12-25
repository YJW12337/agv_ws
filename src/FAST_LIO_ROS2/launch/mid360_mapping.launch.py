import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def prior_parameters(context):
    mode = LaunchConfiguration("prior_mode").perform(context)
    if mode == "legacy":
        return {}
    # output_dir holds this run's diagnostics, not the source mapping session.
    session = LaunchConfiguration("prior_session_dir").perform(context)
    path = os.path.abspath(os.path.join(os.path.expanduser(session), "red_yellow_removed_map_z3.pcd"))
    if not session or not os.path.isfile(path) or not os.path.getsize(path):
        raise RuntimeError(f"Missing MID-360S prior for {mode}: {path}")
    return {
        "scan_to_map_enable": True,
        "prior_map.mode": mode,
        "prior_map.enable": True,
        "prior_map.freeze_map_after_load": True,
        "prior_map.pcd_path": path,
    }


def create_fastlio_node(context):
    output_dir = LaunchConfiguration("output_dir").perform(context).strip()
    if output_dir:
        session_dir = output_dir
    else:
        session_dir = os.path.join(
            LaunchConfiguration("output_root_dir").perform(context),
            LaunchConfiguration("session_name").perform(context),
        )
    log_dir = os.path.join(session_dir, "log")
    os.makedirs(log_dir, exist_ok=True)

    nodes = [
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="laser_mapping",
            output=LaunchConfiguration("output"),
            parameters=[
                LaunchConfiguration("fastlio_config"),
                {
                    **prior_parameters(context),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "diagnostics.internal_timing_log_path": os.path.join(
                        log_dir, "fastlio_internal_timing.csv"
                    ),
                    "diagnostics.imu_callback_timing_log_path": os.path.join(
                        log_dir, "fastlio_imu_callback_timing.csv"
                    ),
                    "diagnostics.lidar_preprocess_timing_log_path": os.path.join(
                        log_dir, "fastlio_lidar_preprocess_timing.csv"
                    ),
                },
            ],
        )
    ]

    # 内存看门狗（只观测、不杀进程）。2026-12-11 的建图发散是内存压力导致的：
    # rviz 占 3.5GB → fastlio_mapping 的 1.4GB 被换到 swap → 每帧 200~800ms
    # → 实时丢帧 → IMU 递推 → 位姿发散。建图没有看门狗时，只有等内核 OOM 杀进程
    # 才留下线索；这里每 2s 把 MemAvailable/swap/各进程 RSS 写进
    # <session>/log/system_memory.csv，并在内存告急时打警告。
    # rss_limit_action=false：建图不允许自动杀节点（FAST-LIO 一死，坐标系就重置，
    # 本轮地图作废），只报警，由人决定停车/分段重跑。
    if LaunchConfiguration("enable_memory_watchdog").perform(context).lower() in ("true", "1"):
        nodes.append(
            Node(
                package="fastlio_nav2_localization",
                executable="system_memory_watchdog.py",
                name="system_memory_watchdog",
                output=LaunchConfiguration("output"),
                parameters=[{
                    "output_dir": session_dir,
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "period_sec": LaunchConfiguration("memory_watchdog_period_sec"),
                    "warn_available_mb": LaunchConfiguration("memory_watchdog_warn_available_mb"),
                    "warn_swap_used_ratio": 0.80,
                    "warn_process_rss_mb": LaunchConfiguration(
                        "memory_watchdog_warn_process_rss_mb"),
                    "watch_names": [
                        "fastlio_mapping",
                        "livox_ros_driver2_node",
                        "keyframe_saver_node",
                        "fastlio_runtime_logger_node",
                    ],
                    "leak_watch_names": ["fastlio_mapping"],
                    "leak_window_samples": 150,
                    "leak_growth_mb": 300.0,
                    "leak_startup_grace_sec": 120.0,
                    "rss_limit_action": False,
                    "status_topic": "/fastlio_nav2/memory/status",
                }],
            )
        )

    return nodes


def generate_launch_description():
    """Livox MID-360S · 车体顶部中间安装版（版本 B）的建图启动文件。

    与 rsairy_mapping.launch.py 参数名保持一致（rslidar_config / start_rslidar 会被忽略），
    所以可以直接用 fastlio_launch:=<本文件> 替换进导航总 launch，但记得同时把
    fastlio_config 指到 mid360_top_center.yaml。

    旧 RSAIRY 版本（rsairy_mapping.launch.py）保持原样，两者互不影响。
    """
    fast_lio_share = get_package_share_directory("fast_lio")
    backend_share = get_package_share_directory("fastlio_loop_backend")
    livox_share = get_package_share_directory("livox_ros_driver2")
    default_session_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    fastlio_config = LaunchConfiguration("fastlio_config")
    livox_config = LaunchConfiguration("livox_config")
    rviz_cfg = LaunchConfiguration("rviz_cfg")
    rviz = LaunchConfiguration("rviz")
    start_livox = LaunchConfiguration("start_livox")
    output = LaunchConfiguration("output")
    use_sim_time = LaunchConfiguration("use_sim_time")
    runtime_logger_config = LaunchConfiguration("runtime_logger_config")
    enable_runtime_logger = LaunchConfiguration("enable_runtime_logger")
    keyframe_config = LaunchConfiguration("keyframe_config")
    enable_keyframe_saver = LaunchConfiguration("enable_keyframe_saver")
    output_root_dir = LaunchConfiguration("output_root_dir")
    session_name = LaunchConfiguration("session_name")
    output_dir = LaunchConfiguration("output_dir")

    return LaunchDescription([
        DeclareLaunchArgument("prior_mode", default_value="legacy", choices=["legacy", "synced", "fixed"]),
        DeclareLaunchArgument("prior_session_dir", default_value=""),
        DeclareLaunchArgument(
            "fastlio_config",
            default_value=os.path.join(fast_lio_share, "config", "mid360_top_center.yaml"),
            description="FAST-LIO 参数：订阅 /livox/lidar + /livox/imu，Livox 原生轴。",
        ),
        DeclareLaunchArgument(
            "livox_config",
            default_value=os.path.join(livox_share, "config", "MID360s_config.json"),
            description="Livox MID-360S 驱动网络配置（host/lidar IP 在这个文件里）。",
        ),
        DeclareLaunchArgument(
            "start_livox",
            default_value="true",
            description="启动 Livox 驱动。驱动已单独运行时设 false。",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="启动 RViz。",
        ),
        DeclareLaunchArgument(
            "rviz_cfg",
            default_value=os.path.join(fast_lio_share, "rviz", "fastlio.rviz"),
            description="RViz 配置。",
        ),
        DeclareLaunchArgument(
            "output",
            default_value="screen",
            description="节点输出位置。",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true.",
        ),
        DeclareLaunchArgument(
            "runtime_logger_config",
            default_value=os.path.join(
                backend_share, "config", "fastlio_runtime_logger.yaml"
            ),
            description="FAST-LIO 运行日志参数文件（通用版，订阅 /livox/lidar + /livox/imu）。",
        ),
        DeclareLaunchArgument(
            "enable_runtime_logger",
            default_value="true",
            description="启动 FAST-LIO 运行与建图质量 CSV 记录节点。",
        ),
        DeclareLaunchArgument(
            "keyframe_config",
            default_value=os.path.join(backend_share, "config", "keyframe_saver.yaml"),
            description="关键帧保存节点配置。",
        ),
        DeclareLaunchArgument(
            "enable_keyframe_saver",
            default_value="true",
            description="启动关键帧保存节点；关闭后无法做离线回环检测。",
        ),
        DeclareLaunchArgument(
            "enable_memory_watchdog",
            default_value="true",
            description="启动内存看门狗（只观测不杀进程），数据写到 <session>/log/system_memory.csv。",
        ),
        DeclareLaunchArgument("memory_watchdog_period_sec", default_value="2.0"),
        DeclareLaunchArgument("memory_watchdog_warn_available_mb", default_value="1200.0"),
        DeclareLaunchArgument("memory_watchdog_warn_process_rss_mb", default_value="1800.0"),
        DeclareLaunchArgument(
            "output_root_dir",
            default_value="mapping_sessions",
            description="建图或导航运行 session 的根目录。",
        ),
        DeclareLaunchArgument(
            "session_name",
            default_value=default_session_name,
            description="本次建图或导航运行的 session 目录名。",
        ),
        DeclareLaunchArgument(
            "output_dir",
            default_value="",
            description="可选的完整输出目录，设置后覆盖 output_root_dir/session_name。",
        ),
        Node(
            package="livox_ros_driver2",
            executable="livox_ros_driver2_node",
            name="livox_lidar_publisher",
            output=output,
            parameters=[{
                "xfer_format": 1,          # 1 = CustomMsg（FAST-LIO Livox 预处理需要）
                "multi_topic": 0,
                "data_src": 0,
                "publish_freq": 10.0,
                "output_data_type": 0,
                "frame_id": "livox_frame",
                "lvx_file_path": "",
                "user_config_path": livox_config,
                "cmdline_input_bd_code": "livox0000000001",
            }],
            # 与 RSAIRY 驱动同样的自愈策略：内核 OOM/内存看门狗回收后自动重启，
            # 否则点云一断、FAST-LIO 和定位全部停摆，现场只看到「算法不工作」。
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(start_livox),
        ),
        OpaqueFunction(function=create_fastlio_node),
        Node(
            package="fastlio_loop_backend",
            executable="keyframe_saver_node",
            name="keyframe_saver_node",
            output=output,
            parameters=[
                keyframe_config,
                {
                    "output_root_dir": output_root_dir,
                    "session_name": session_name,
                    "output_dir": output_dir,
                },
            ],
            condition=IfCondition(enable_keyframe_saver),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="fastlio_runtime_logger_node",
            name="fastlio_runtime_logger_node",
            output=output,
            parameters=[
                runtime_logger_config,
                {
                    "output_root_dir": output_root_dir,
                    "session_name": session_name,
                    "output_dir": output_dir,
                    "use_sim_time": use_sim_time,
                },
            ],
            condition=IfCondition(enable_runtime_logger),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_cfg],
            output=output,
            condition=IfCondition(rviz),
        ),
    ])
