import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")
    default_session_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    config = LaunchConfiguration("config")
    output_root_dir = LaunchConfiguration("output_root_dir")
    session_name = LaunchConfiguration("session_name")
    output_dir = LaunchConfiguration("output_dir")
    cloud_topic = LaunchConfiguration("cloud_topic")
    odom_topic = LaunchConfiguration("odom_topic")
    keyframe_topic = LaunchConfiguration("keyframe_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "keyframe_saver.yaml"),
            description="Keyframe saver parameter file.",
        ),
        DeclareLaunchArgument(
            "output_root_dir",
            default_value="mapping_sessions",
            description="Root directory for mapping sessions.",
        ),
        DeclareLaunchArgument(
            "session_name",
            default_value=default_session_name,
            description="关键帧保存目录名；与 rsairy_mapping.launch.py 使用相同值即可共用 session。",
        ),
        DeclareLaunchArgument(
            "output_dir",
            default_value="",
            description="Optional full output directory. Overrides output_root_dir/session_name.",
        ),
        DeclareLaunchArgument(
            "cloud_topic",
            default_value="/cloud_registered_body",
            description="FAST-LIO2 keyframe cloud topic.",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/Odometry",
            description="FAST-LIO2 odometry topic.",
        ),
        DeclareLaunchArgument(
            "keyframe_topic",
            default_value="/fastlio_loop/keyframe",
            description="Published keyframe message topic.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="keyframe_saver_node",
            name="keyframe_saver_node",
            output="screen",
            parameters=[
                config,
                {
                    "output_root_dir": output_root_dir,
                    "session_name": session_name,
                    "output_dir": output_dir,
                    "cloud_topic": cloud_topic,
                    "odom_topic": odom_topic,
                    "keyframe_topic": keyframe_topic,
                },
            ],
        ),
    ])
