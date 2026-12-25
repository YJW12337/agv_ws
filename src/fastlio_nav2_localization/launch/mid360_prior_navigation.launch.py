"""MID-360S top-center navigation with the mapping session's frozen prior."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav = get_package_share_directory("fastlio_nav2_localization")
    robot = get_package_share_directory("fastlio_robot_description")
    lio = get_package_share_directory("fast_lio")
    return LaunchDescription([
        DeclareLaunchArgument("session_dir", description="建图 session 路径，含 red_yellow_removed_map_z3.pcd"),
        DeclareLaunchArgument(
            "prior_mode", default_value="synced", choices=["synced", "fixed"],
            description="synced 同步已采纳的纠偏，fixed 仅初始化与人工重定位。",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav, "launch", "nav2_bevplace_fastlio_odom_launch.py")
            ),
            launch_arguments={
                "session_dir": LaunchConfiguration("session_dir"),
                "prior_mode": LaunchConfiguration("prior_mode"),
                "robot_launch": os.path.join(robot, "launch", "mid360_robot_state_publisher_launch.py"),
                "fastlio_launch": os.path.join(lio, "launch", "mid360_mapping.launch.py"),
                "fastlio_config": os.path.join(lio, "config", "mid360_top_center.yaml"),
                "odom_bridge_config": os.path.join(nav, "config", "fastlio_odom_bridge_mid360.yaml"),
                "config": os.path.join(nav, "config", "bevplace_relocalization_livox.yaml"),
                "local_tracking_config": os.path.join(nav, "config", "teaser_feature_relocalization_livox.yaml"),
                "start_imu_republish": "false",
                "pointcloud_topic": "/cloud_registered_imu",
                "source_axes_order": "x,y,z",
                "source_axes_signs": "1,1,1",
                "manual_pose_search_enable": "true",
            }.items(),
        ),
    ])
