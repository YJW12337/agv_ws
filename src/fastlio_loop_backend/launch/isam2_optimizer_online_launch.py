import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")
    run_once = LaunchConfiguration("run_once")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "isam2_optimizer_online.yaml"),
            description="Online iSAM2 optimizer parameter file.",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="Mapping session directory or root directory containing timestamp sessions.",
        ),
        DeclareLaunchArgument(
            "run_once",
            default_value="false",
            description="Run one incremental update and exit.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="isam2_optimizer_online_node",
            name="isam2_optimizer_online_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "run_once": ParameterValue(run_once, value_type=bool),
                },
            ],
        ),
    ])
