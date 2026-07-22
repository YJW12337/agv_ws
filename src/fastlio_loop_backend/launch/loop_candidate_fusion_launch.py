import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    offline_mode = LaunchConfiguration("offline_mode")
    session_dir = LaunchConfiguration("session_dir")
    shared_input_topic = LaunchConfiguration("shared_input_topic")
    sc_input_topic = LaunchConfiguration("sc_input_topic")
    btc_input_topic = LaunchConfiguration("btc_input_topic")
    output_topic = LaunchConfiguration("output_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "loop_candidate_fusion.yaml"),
            description="SC/BTC 候选融合参数文件。",
        ),
        DeclareLaunchArgument(
            "offline_mode",
            default_value="false",
            description="读取历史候选文件、输出融合文件后退出。",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="",
            description="包含 poses_raw.txt 和候选文件的 mapping session。",
        ),
        DeclareLaunchArgument(
            "shared_input_topic",
            default_value="/fastlio_loop/loop_candidate_raw",
            description="SC/BTC 共享原始候选 topic，空字符串表示禁用。",
        ),
        DeclareLaunchArgument(
            "sc_input_topic",
            default_value="/fastlio_loop/sc_candidate_raw",
            description="SC 独立原始候选 topic，空字符串表示禁用。",
        ),
        DeclareLaunchArgument(
            "btc_input_topic",
            default_value="/fastlio_loop/btc_candidate_raw",
            description="BTC 独立原始候选 topic，空字符串表示禁用。",
        ),
        DeclareLaunchArgument(
            "output_topic",
            default_value="/fastlio_loop/loop_candidate_fused",
            description="融合后送入 GICP verifier 的候选 topic。",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="loop_candidate_fusion_node",
            name="loop_candidate_fusion_node",
            output="screen",
            parameters=[
                config,
                {
                    "offline_mode": offline_mode,
                    "session_dir": session_dir,
                    "shared_input_topic": shared_input_topic,
                    "sc_input_topic": sc_input_topic,
                    "btc_input_topic": btc_input_topic,
                    "output_topic": output_topic,
                },
            ],
        ),
    ])
