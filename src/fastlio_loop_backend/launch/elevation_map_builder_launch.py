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
    input_pcd = LaunchConfiguration("input_pcd")
    input_probability_csv = LaunchConfiguration("input_probability_csv")
    output_cropped_pcd = LaunchConfiguration("output_cropped_pcd")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "elevation_map_builder.yaml"),
            description="Elevation map builder parameter file.",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="Mapping session directory containing cleaned map and optional probability CSV.",
        ),
        DeclareLaunchArgument(
            "input_pcd",
            default_value="cleaned_corrected_map.pcd",
            description="Input PCD path relative to session_dir. Set empty to rebuild from poses/keyframes.",
        ),
        DeclareLaunchArgument(
            "input_probability_csv",
            default_value="voxel_probability_map.csv",
            description="Optional dynamic cleaner voxel probability CSV relative to session_dir.",
        ),
        DeclareLaunchArgument(
            "output_cropped_pcd",
            default_value="elevation_cropped_map.pcd",
            description="Height-cropped PCD output path relative to session_dir. Set empty to skip.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="elevation_map_builder_node",
            name="elevation_map_builder_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "input_pcd": input_pcd,
                    "input_probability_csv": input_probability_csv,
                    "output_cropped_pcd": output_cropped_pcd,
                },
            ],
        ),
    ])
