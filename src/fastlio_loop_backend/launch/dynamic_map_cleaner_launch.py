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
    poses_file = LaunchConfiguration("poses_file")
    output_static_pcd = LaunchConfiguration("output_static_pcd")
    output_dynamic_pcd = LaunchConfiguration("output_dynamic_pcd")
    output_colored_debug_pcd = LaunchConfiguration("output_colored_debug_pcd")
    output_red_yellow_removed_pcd = LaunchConfiguration("output_red_yellow_removed_pcd")
    output_debug_csv = LaunchConfiguration("output_debug_csv")
    output_probability_pcd = LaunchConfiguration("output_probability_pcd")
    output_probability_csv = LaunchConfiguration("output_probability_csv")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "dynamic_map_cleaner.yaml"),
            description="Dynamic map cleaner parameter file.",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="Mapping session directory containing poses and keyframes.",
        ),
        DeclareLaunchArgument(
            "poses_file",
            default_value="poses_optimized.txt",
            description="Pose file name relative to session_dir.",
        ),
        DeclareLaunchArgument(
            "output_static_pcd",
            default_value="cleaned_corrected_map.pcd",
            description="Cleaned static map output path relative to session_dir.",
        ),
        DeclareLaunchArgument(
            "output_dynamic_pcd",
            default_value="removed_dynamic.pcd",
            description="Removed dynamic points output path relative to session_dir.",
        ),
        DeclareLaunchArgument(
            "output_colored_debug_pcd",
            default_value="colored_dynamic_debug.pcd",
            description="Colored dynamic classification debug PCD path relative to session_dir.",
        ),
        DeclareLaunchArgument(
            "output_red_yellow_removed_pcd",
            default_value="red_yellow_removed_map.pcd",
            description="Map with red dynamic and yellow uncertain object-layer candidates removed.",
        ),
        DeclareLaunchArgument(
            "output_debug_csv",
            default_value="dynamic_voxels.csv",
            description="Voxel classification debug CSV path relative to session_dir.",
        ),
        DeclareLaunchArgument(
            "output_probability_pcd",
            default_value="voxel_probability_map.pcd",
            description="Colored voxel probability map PCD path relative to session_dir.",
        ),
        DeclareLaunchArgument(
            "output_probability_csv",
            default_value="voxel_probability_map.csv",
            description="Voxel probability debug CSV path relative to session_dir.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="dynamic_map_cleaner_node",
            name="dynamic_map_cleaner_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "poses_file": poses_file,
                    "output_static_pcd": output_static_pcd,
                    "output_dynamic_pcd": output_dynamic_pcd,
                    "output_colored_debug_pcd": output_colored_debug_pcd,
                    "output_red_yellow_removed_pcd": output_red_yellow_removed_pcd,
                    "output_debug_csv": output_debug_csv,
                    "output_probability_pcd": output_probability_pcd,
                    "output_probability_csv": output_probability_csv,
                },
            ],
        ),
    ])
