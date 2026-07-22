import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")
    default_session_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    config = LaunchConfiguration("config")
    output_root_dir = LaunchConfiguration("output_root_dir")
    session_name = LaunchConfiguration("session_name")
    output_dir = LaunchConfiguration("output_dir")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "fastlio_runtime_logger.yaml"),
            description="FAST-LIO runtime logger parameter file.",
        ),
        DeclareLaunchArgument(
            "output_root_dir",
            default_value="mapping_sessions",
            description="Root directory for mapping sessions.",
        ),
        DeclareLaunchArgument(
            "session_name",
            default_value=default_session_name,
            description="Session folder name. Keep this equal to the keyframe saver session.",
        ),
        DeclareLaunchArgument(
            "output_dir",
            default_value="",
            description="Optional full session directory. Overrides output_root_dir/session_name.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="fastlio_runtime_logger_node",
            name="fastlio_runtime_logger_node",
            output="screen",
            parameters=[
                config,
                {
                    "output_root_dir": output_root_dir,
                    "session_name": session_name,
                    "output_dir": output_dir,
                },
            ],
        ),
    ])
