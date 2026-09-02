import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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

    # FAST-LIO 内部 timing 也写进同一 session，便于把性能与 odom/配准质量逐帧对照。
    return [
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="laser_mapping",
            output=LaunchConfiguration("output"),
            parameters=[
                LaunchConfiguration("fastlio_config"),
                {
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


def generate_launch_description():
    fast_lio_share = get_package_share_directory("fast_lio")
    backend_share = get_package_share_directory("fastlio_loop_backend")
    default_session_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    rslidar_config = LaunchConfiguration("rslidar_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    rviz_cfg = LaunchConfiguration("rviz_cfg")
    rviz = LaunchConfiguration("rviz")
    start_rslidar = LaunchConfiguration("start_rslidar")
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
        DeclareLaunchArgument(
            "rslidar_config",
            default_value=os.path.join(fast_lio_share, "config", "rslidar_rsairy_fastlio.yaml"),
            description="RSAIRY rslidar_sdk config for direct FAST-LIO input.",
        ),
        DeclareLaunchArgument(
            "fastlio_config",
            default_value=os.path.join(fast_lio_share, "config", "rsairy.yaml"),
            description="FAST-LIO config subscribing /rslidar_points and /rslidar_imu_data directly.",
        ),
        DeclareLaunchArgument(
            "start_rslidar",
            default_value="true",
            description="Start rslidar_sdk in this launch. Set false if the driver is already running.",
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
        DeclareLaunchArgument(
            "output",
            default_value="screen",
            description="节点输出位置。screen 用于查看 RSAIRY preprocess 诊断。",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true.",
        ),
        DeclareLaunchArgument(
            "runtime_logger_config",
            default_value=os.path.join(
                backend_share, "config", "fastlio_runtime_logger_rsairy.yaml"
            ),
            description="RSAIRY FAST-LIO 运行日志参数文件。",
        ),
        DeclareLaunchArgument(
            "enable_runtime_logger",
            default_value="true",
            description="启动 FAST-LIO 运行与建图质量 CSV 记录节点。",
        ),
        DeclareLaunchArgument(
            "keyframe_config",
            default_value=os.path.join(backend_share, "config", "keyframe_saver.yaml"),
            description="关键帧保存节点配置，直连建图也保存关键帧供离线 BEVPlace 回环。",
        ),
        DeclareLaunchArgument(
            "enable_keyframe_saver",
            default_value="true",
            description="启动关键帧保存节点；关闭后无法做离线回环检测。",
        ),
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
            package="rslidar_sdk",
            namespace="rslidar_sdk",
            executable="rslidar_sdk_node",
            name="rslidar_sdk_node",
            output=output,
            parameters=[{"config_path": rslidar_config}],
            condition=IfCondition(start_rslidar),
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
