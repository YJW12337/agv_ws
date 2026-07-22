import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("rsairy_to_livox_bridge")
    default_params = os.path.join(share_dir, "config", "pcd_map_processor.yaml")

    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="YAML parameters for offline PCD map processing.",
            ),
            Node(
                package="rsairy_to_livox_bridge",
                executable="pcd_map_processor_node",
                name="pcd_map_processor_node",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
