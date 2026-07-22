import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    default_config = os.path.join(share_dir, "config", "teaser_feature_relocalization.yaml")
    default_rviz_config = os.path.join(share_dir, "rviz", "fastlio_nav2_relocalization.rviz")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    source_already_ros_frame = LaunchConfiguration("source_already_ros_frame")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("rviz", default_value="true", description="启动 RViz 查看 TEASER 重定位效果。"),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz_config, description="RViz 配置。"),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-06-12_15-29-00",
            description="包含 poses_optimized.txt、keyframes 和 red_yellow_removed_map.pcd 的建图 session。",
        ),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("lidar_frame", default_value="imu_link"),
        DeclareLaunchArgument("source_already_ros_frame", default_value="true"),
        Node(
            package="fastlio_nav2_localization",
            executable="teaser_feature_relocalization_node",
            name="teaser_feature_relocalization_node",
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
                    # 复用现有 RViz 配置的显示项，但数据来源是 TEASER 新节点。
                    "local_submap_topic": "/fastlio_nav2/local_submap",
                    "target_submap_topic": "/fastlio_nav2/target_submap",
                    "aligned_submap_topic": "/fastlio_nav2/aligned_submap",
                },
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="fastlio_nav2_teaser_rviz",
            arguments=["-d", rviz_config],
            output="screen",
            additional_env={
                "__NV_PRIME_RENDER_OFFLOAD": "1",
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
                "__VK_LAYER_NV_optimus": "NVIDIA_only",
                "LIBGL_ALWAYS_SOFTWARE": "0",
            },
            condition=IfCondition(rviz),
        ),
    ])
