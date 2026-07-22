import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "pose_graph_optimizer_offline.yaml"),
            description="Offline pose graph optimizer parameter file.",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="Mapping session directory containing poses_raw.txt and loop_edges_verified.txt.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="pose_graph_optimizer_offline_node",
            name="pose_graph_optimizer_offline_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                },
            ],
        ),
    ])
