import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")
    poses_file = LaunchConfiguration("poses_file")
    output_map_image = LaunchConfiguration("output_map_image")
    output_map_yaml = LaunchConfiguration("output_map_yaml")
    output_debug_csv = LaunchConfiguration("output_debug_csv")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(share_dir, "config", "raycast_occupancy_grid.yaml"),
            description="Ray casting occupancy grid 参数文件。",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="包含 poses_optimized.txt 和 keyframes/*.pcd 的建图 session。",
        ),
        DeclareLaunchArgument(
            "poses_file",
            default_value="poses_optimized.txt",
            description="session 内的位姿文件。",
        ),
        DeclareLaunchArgument(
            "output_map_image",
            default_value="raycast_occupancy_grid.pgm",
            description="输出 PGM，相对路径会写到 session_dir 下。",
        ),
        DeclareLaunchArgument(
            "output_map_yaml",
            default_value="raycast_occupancy_grid.yaml",
            description="输出 Nav2 map yaml，相对路径会写到 session_dir 下。",
        ),
        DeclareLaunchArgument(
            "output_debug_csv",
            default_value="raycast_occupancy_grid.csv",
            description="输出每个观测 cell 的 log-odds 调试表。",
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="raycast_occupancy_grid_node",
            name="raycast_occupancy_grid_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "poses_file": poses_file,
                    "output_map_image": output_map_image,
                    "output_map_yaml": output_map_yaml,
                    "output_debug_csv": output_debug_csv,
                },
            ],
        ),
    ])
