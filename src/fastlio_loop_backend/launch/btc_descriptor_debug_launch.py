import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")
    playback_rate_hz = LaunchConfiguration("playback_rate_hz")
    start_keyframe_id = LaunchConfiguration("start_keyframe_id")
    end_keyframe_id = LaunchConfiguration("end_keyframe_id")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "btc_indoor.yaml"),
            description="正式 BTC 节点使用的室内参数文件。",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="包含 poses_raw.txt 与 keyframes/ 的历史 session。",
        ),
        DeclareLaunchArgument(
            "playback_rate_hz",
            default_value="1.0",
            description="正式 BTC 离线处理的可视化速度；1.0 表示每秒显示一帧。",
        ),
        DeclareLaunchArgument(
            "start_keyframe_id",
            default_value="-1",
            description="从指定关键帧开始发布可视化；之前帧仍正常建立 BTC 数据库。",
        ),
        DeclareLaunchArgument(
            "end_keyframe_id",
            default_value="-1",
            description="最后一个可视化关键帧；非负时显示后停止正式 BTC 离线节点。",
        ),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(backend_share, "config", "btc_descriptor_debug.rviz"),
        ),
        Node(
            package="fastlio_loop_backend",
            executable="btc_loop_detector_node",
            name="btc_loop_detector_node",
            output="screen",
            parameters=[
                config,
                {
                    "offline_mode": True,
                    "session_dir": session_dir,
                    "publish_loop_candidates": False,
                    "write_loop_edges": False,
                    "write_debug_stats": False,
                    "publish_descriptor_visualization": True,
                    "descriptor_visualization_rate_hz": ParameterValue(
                        playback_rate_hz, value_type=float
                    ),
                    "visualization_start_keyframe_id": ParameterValue(
                        start_keyframe_id, value_type=int
                    ),
                    "visualization_end_keyframe_id": ParameterValue(
                        end_keyframe_id, value_type=int
                    ),
                    "stop_after_visualization_end": True,
                },
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="btc_descriptor_debug_rviz",
            output="screen",
            arguments=["-d", rviz_config],
            additional_env={
                "__NV_PRIME_RENDER_OFFLOAD": "1",
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
                "__VK_LAYER_NV_optimus": "NVIDIA_only",
                "LIBGL_ALWAYS_SOFTWARE": "0",
            },
            condition=IfCondition(rviz),
        ),
    ])
