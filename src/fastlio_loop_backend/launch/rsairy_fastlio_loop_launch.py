import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bridge_share = get_package_share_directory("rsairy_to_livox_bridge")
    fast_lio_share = get_package_share_directory("fast_lio")
    backend_share = get_package_share_directory("fastlio_loop_backend")

    rslidar_config = LaunchConfiguration("rslidar_config")
    bridge_config = LaunchConfiguration("bridge_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    keyframe_config = LaunchConfiguration("keyframe_config")
    fastlio_logger_config = LaunchConfiguration("fastlio_logger_config")
    scan_context_config = LaunchConfiguration("scan_context_config")
    btc_loop_config = LaunchConfiguration("btc_loop_config")
    loop_candidate_fusion_config = LaunchConfiguration("loop_candidate_fusion_config")
    online_loop_backend_config = LaunchConfiguration("online_loop_backend_config")
    isam2_optimizer_config = LaunchConfiguration("isam2_optimizer_config")
    output_root_dir = LaunchConfiguration("output_root_dir")
    session_name = LaunchConfiguration("session_name")
    output_dir = LaunchConfiguration("output_dir")
    isam2_session_dir = LaunchConfiguration("isam2_session_dir")
    keyframe_topic = LaunchConfiguration("keyframe_topic")
    loop_candidate_topic = LaunchConfiguration("loop_candidate_topic")
    sc_candidate_raw_topic = LaunchConfiguration("sc_candidate_raw_topic")
    btc_candidate_raw_topic = LaunchConfiguration("btc_candidate_raw_topic")
    enable_scan_context_loop = LaunchConfiguration("enable_scan_context_loop")
    enable_fastlio_log = LaunchConfiguration("enable_fastlio_log")
    enable_btc_loop = LaunchConfiguration("enable_btc_loop")
    online_loop_backend = LaunchConfiguration("online_loop_backend")
    isam2_optimizer_online = LaunchConfiguration("isam2_optimizer_online")
    rviz_cfg = LaunchConfiguration("rviz_cfg")
    rviz = LaunchConfiguration("rviz")
    default_session_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    return LaunchDescription([
        DeclareLaunchArgument(
            "rslidar_config",
            default_value=os.path.join(bridge_share, "config", "rslidar_rsairy.yaml"),
            description="RSAIRY rslidar_sdk config.",
        ),
        DeclareLaunchArgument(
            "bridge_config",
            default_value=os.path.join(bridge_share, "config", "bridge.yaml"),
            description="RSAIRY to Livox bridge config.",
        ),
        DeclareLaunchArgument(
            "fastlio_config",
            default_value=os.path.join(bridge_share, "config", "fastlio_rsairy_livox.yaml"),
            description="FAST-LIO config using /livox/lidar and /livox/imu.",
        ),
        DeclareLaunchArgument(
            "keyframe_config",
            default_value=os.path.join(backend_share, "config", "keyframe_saver.yaml"),
            description="Keyframe saver config.",
        ),
        DeclareLaunchArgument(
            "scan_context_config",
            default_value=os.path.join(backend_share, "config", "scan_context.yaml"),
            description="Scan Context config.",
        ),
        DeclareLaunchArgument(
            "fastlio_logger_config",
            default_value=os.path.join(backend_share, "config", "fastlio_runtime_logger.yaml"),
            description="FAST-LIO runtime logger config.",
        ),
        DeclareLaunchArgument(
            "btc_loop_config",
            default_value=os.path.join(backend_share, "config", "btc_indoor.yaml"),
            description="Indoor BTC loop detector config.",
        ),
        DeclareLaunchArgument(
            "loop_candidate_fusion_config",
            default_value=os.path.join(backend_share, "config", "loop_candidate_fusion.yaml"),
            description="SC/BTC reverse-sequence candidate fusion config.",
        ),
        DeclareLaunchArgument(
            "online_loop_backend_config",
            default_value=os.path.join(backend_share, "config", "online_loop_backend.yaml"),
            description="Online loop geometric verifier config.",
        ),
        DeclareLaunchArgument(
            "isam2_optimizer_config",
            default_value=os.path.join(backend_share, "config", "isam2_optimizer_online.yaml"),
            description="Online iSAM2 optimizer config.",
        ),
        DeclareLaunchArgument(
            "output_root_dir",
            default_value="mapping_sessions",
            description="Root directory for mapping sessions.",
        ),
        DeclareLaunchArgument(
            "session_name",
            default_value=default_session_name,
            description="Session folder name shared by keyframe/log/online backend nodes.",
        ),
        DeclareLaunchArgument(
            "output_dir",
            default_value="",
            description="Optional full session directory. Overrides output_root_dir/session_name.",
        ),
        DeclareLaunchArgument(
            "isam2_session_dir",
            default_value=output_root_dir,
            description="Session directory or root directory watched by the online iSAM2 optimizer.",
        ),
        DeclareLaunchArgument(
            "keyframe_topic",
            default_value="/fastlio_loop/keyframe",
            description="Keyframe message topic shared by keyframe saver and loop detectors.",
        ),
        DeclareLaunchArgument(
            "loop_candidate_topic",
            default_value="/fastlio_loop/loop_candidate",
            description="Loop candidate topic consumed by the online verifier.",
        ),
        DeclareLaunchArgument(
            "sc_candidate_raw_topic",
            default_value="/fastlio_loop/sc_candidate_raw",
            description="Raw Scan Context top-K candidate topic consumed by the fusion node.",
        ),
        DeclareLaunchArgument(
            "btc_candidate_raw_topic",
            default_value="/fastlio_loop/btc_candidate_raw",
            description="Raw BTC top-K candidate topic consumed by the fusion node.",
        ),
        DeclareLaunchArgument(
            "enable_scan_context_loop",
            default_value="false",
            description="历史 Scan Context 回环已停用；默认离线使用 BEVPlace A_all。",
        ),
        DeclareLaunchArgument(
            "enable_fastlio_log",
            default_value="true",
            description="Save per-frame FAST-LIO runtime CSV under the session log directory.",
        ),
        DeclareLaunchArgument(
            "enable_btc_loop",
            default_value="false",
            description="历史 BTC 回环已停用；默认离线使用 BEVPlace A_all。",
        ),
        DeclareLaunchArgument(
            "online_loop_backend",
            default_value="false",
            description="在线 SC/BTC 回环后端已停用；建图结束后运行 BEVPlace 离线回环。",
        ),
        DeclareLaunchArgument(
            "isam2_optimizer_online",
            default_value="false",
            description="在线回环优化已停用；由 BEVPlace 离线流程完成位姿图优化。",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Start RViz.",
        ),
        DeclareLaunchArgument(
            "rviz_cfg",
            default_value=os.path.join(fast_lio_share, "rviz", "fastlio.rviz"),
            description="RViz config.",
        ),
        Node(
            package="rslidar_sdk",
            namespace="rslidar_sdk",
            executable="rslidar_sdk_node",
            name="rslidar_sdk_node",
            output="screen",
            parameters=[{"config_path": rslidar_config}],
            # 驱动有无界增长（实测 +324MB/30s，涨到 anon-rss 2.9GB 被内核 global_oom 杀）；
            # 没有 respawn 时它一死点云流永久断掉、建图/定位全部失效，而现场只看到「算法不工作」。
            # glibc 对大块释放的默认行为会让每帧 2.2MB 的点云缓冲留在进程堆里不还给内核。
            # 固定 mmap/trim 阈值后大块按 mmap 分配、释放即归还；arena 限制到 2 个。
            additional_env={
                "MALLOC_MMAP_THRESHOLD_": "131072",
                "MALLOC_TRIM_THRESHOLD_": "131072",
                "MALLOC_ARENA_MAX": "2",
            },
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package="rsairy_to_livox_bridge",
            executable="rsairy_to_livox_bridge_node",
            name="rsairy_to_livox_bridge",
            output="screen",
            parameters=[bridge_config],
        ),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="laser_mapping",
            output="screen",
            parameters=[fastlio_config],
        ),
        Node(
            package="fastlio_loop_backend",
            executable="keyframe_saver_node",
            name="keyframe_saver_node",
            output="screen",
            parameters=[
                keyframe_config,
                {
                    "output_root_dir": output_root_dir,
                    "session_name": session_name,
                    "output_dir": output_dir,
                    "keyframe_topic": keyframe_topic,
                },
            ],
        ),
        Node(
            package="fastlio_loop_backend",
            executable="fastlio_runtime_logger_node",
            name="fastlio_runtime_logger_node",
            output="screen",
            parameters=[
                fastlio_logger_config,
                {
                    "output_root_dir": output_root_dir,
                    "session_name": session_name,
                    "output_dir": output_dir,
                },
            ],
            condition=IfCondition(enable_fastlio_log),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="scan_context_node",
            name="scan_context_node",
            output="screen",
            parameters=[
                scan_context_config,
                {
                    "keyframe_topic": keyframe_topic,
                    "loop_candidate_topic": sc_candidate_raw_topic,
                },
            ],
            condition=IfCondition(enable_scan_context_loop),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="btc_loop_detector_node",
            name="btc_loop_detector_node",
            output="screen",
            parameters=[
                btc_loop_config,
                {
                    "keyframe_topic": keyframe_topic,
                    "loop_candidate_topic": btc_candidate_raw_topic,
                },
            ],
            condition=IfCondition(enable_btc_loop),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="loop_candidate_fusion_node",
            name="loop_candidate_fusion_node",
            output="screen",
            parameters=[
                loop_candidate_fusion_config,
                {
                    "shared_input_topic": "",
                    "sc_input_topic": sc_candidate_raw_topic,
                    "btc_input_topic": btc_candidate_raw_topic,
                    "output_topic": loop_candidate_topic,
                },
            ],
            condition=IfCondition(online_loop_backend),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="online_loop_backend_node",
            name="online_loop_backend_node",
            output="screen",
            parameters=[
                online_loop_backend_config,
                {
                    "loop_candidate_topic": loop_candidate_topic,
                },
            ],
            condition=IfCondition(online_loop_backend),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="isam2_optimizer_online_node",
            name="isam2_optimizer_online_node",
            output="screen",
            parameters=[
                isam2_optimizer_config,
                {
                    "session_dir": isam2_session_dir,
                },
            ],
            condition=IfCondition(isam2_optimizer_online),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_cfg],
            condition=IfCondition(rviz),
        ),
    ])
