from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    default_config = os.path.join(share_dir, "config", "fastlio_odom_bridge.yaml")

    config = LaunchConfiguration("config")
    fastlio_odom_topic = LaunchConfiguration("fastlio_odom_topic")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    imu_frame = LaunchConfiguration("imu_frame")
    base_to_imu_source = LaunchConfiguration("base_to_imu_source")
    enable_odom_input = LaunchConfiguration("enable_odom_input")
    publish_tf = LaunchConfiguration("publish_tf")
    publish_odom = LaunchConfiguration("publish_odom")
    republish_body_cloud = LaunchConfiguration("republish_body_cloud")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("fastlio_odom_topic", default_value="/Odometry"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("imu_frame", default_value="imu_link"),
        DeclareLaunchArgument("base_to_imu_source", default_value="tf"),
        DeclareLaunchArgument("enable_odom_input", default_value="true", description="是否订阅 FAST-LIO /Odometry。"),
        DeclareLaunchArgument("publish_tf", default_value="true", description="是否发布 odom->base_link。"),
        DeclareLaunchArgument("publish_odom", default_value="true", description="是否发布 /fastlio_nav2/odom。"),
        DeclareLaunchArgument("republish_body_cloud", default_value="true"),
        Node(
            package="fastlio_nav2_localization",
            executable="fastlio_odom_to_base_node",
            name="fastlio_odom_to_base_node",
            output="screen",
            parameters=[
                config,
                {
                    "fastlio_odom_topic": fastlio_odom_topic,
                    "odom_frame": odom_frame,
                    "base_frame": base_frame,
                    "imu_frame": imu_frame,
                    "base_to_imu_source": base_to_imu_source,
                    "enable_odom_input": ParameterValue(enable_odom_input, value_type=bool),
                    "publish_tf": ParameterValue(publish_tf, value_type=bool),
                    "publish_odom": ParameterValue(publish_odom, value_type=bool),
                    "republish_body_cloud": ParameterValue(republish_body_cloud, value_type=bool),
                },
            ],
        ),
    ])
