import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    keyframe_topic = LaunchConfiguration("keyframe_topic")
    loop_candidate_topic = LaunchConfiguration("loop_candidate_topic")
    offline_mode = LaunchConfiguration("offline_mode")
    session_dir = LaunchConfiguration("session_dir")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "btc_indoor.yaml"),
            description="Indoor BTC loop detector parameter file.",
        ),
        DeclareLaunchArgument(
            "keyframe_topic",
            default_value="/fastlio_loop/keyframe",
            description="Keyframe topic from keyframe_saver_node.",
        ),
        DeclareLaunchArgument(
            "loop_candidate_topic",
            default_value="/fastlio_loop/loop_candidate",
            description="Loop candidate topic shared by SC/BTC detectors.",
        ),
        DeclareLaunchArgument(
            "offline_mode",
            default_value="false",
            description="Run BTC on an existing mapping session and exit.",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="",
            description="Mapping session directory for offline mode.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="btc_loop_detector_node",
            name="btc_loop_detector_node",
            output="screen",
            parameters=[
                config,
                {
                    "keyframe_topic": keyframe_topic,
                    "loop_candidate_topic": loop_candidate_topic,
                    "offline_mode": offline_mode,
                    "session_dir": session_dir,
                },
            ],
        ),
    ])
