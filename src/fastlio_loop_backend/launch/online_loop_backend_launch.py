import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    loop_candidate_topic = LaunchConfiguration("loop_candidate_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "online_loop_backend.yaml"),
            description="Online loop backend parameter file.",
        ),
        DeclareLaunchArgument(
            "loop_candidate_topic",
            default_value="/fastlio_loop/loop_candidate",
            description="Loop candidate topic shared by SC/BTC detectors.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="online_loop_backend_node",
            name="online_loop_backend_node",
            output="screen",
            parameters=[
                config,
                {
                    "loop_candidate_topic": loop_candidate_topic,
                },
            ],
        ),
    ])
