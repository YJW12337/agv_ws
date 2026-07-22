from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    default_config = os.path.join(share_dir, "config", "pcd_relocalization.yaml")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    source_already_ros_frame = LaunchConfiguration("source_already_ros_frame")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("session_dir", default_value="mapping_sessions/2026-06-05"),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("lidar_frame", default_value="imu_link"),
        DeclareLaunchArgument("source_already_ros_frame", default_value="true"),
        Node(
            package="fastlio_nav2_localization",
            executable="pcd_relocalization_node",
            name="pcd_relocalization_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "pointcloud_topic": pointcloud_topic,
                    "map_frame": map_frame,
                    "odom_frame": odom_frame,
                    "base_frame": base_frame,
                    "lidar_frame": lidar_frame,
                    "source_already_ros_frame": ParameterValue(source_already_ros_frame, value_type=bool),
                },
            ],
        ),
    ])
