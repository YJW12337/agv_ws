import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bridge_share = get_package_share_directory("rsairy_to_livox_bridge")
    fast_lio_share = get_package_share_directory("fast_lio")

    rslidar_config = LaunchConfiguration("rslidar_config")
    bridge_config = LaunchConfiguration("bridge_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    rviz_cfg = LaunchConfiguration("rviz_cfg")
    rviz = LaunchConfiguration("rviz")
    output = LaunchConfiguration("output")

    return LaunchDescription([
        DeclareLaunchArgument(
            "rslidar_config",
            default_value=os.path.join(bridge_share, "config", "rslidar_rsairy.yaml"),
            description="RSAIRY rslidar_sdk config.",
        ),
        DeclareLaunchArgument(
            "bridge_config",
            default_value=os.path.join(bridge_share, "config", "bridge.yaml"),
            description="RSAIRY to Livox bridge config.",
        ),
        DeclareLaunchArgument(
            "fastlio_config",
            default_value=os.path.join(bridge_share, "config", "fastlio_rsairy_livox.yaml"),
            description="FAST-LIO config using /livox/lidar and /livox/imu.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Start RViz.",
        ),
        DeclareLaunchArgument(
            "rviz_cfg",
            default_value=os.path.join(fast_lio_share, "rviz", "fastlio.rviz"),
            description="RViz config.",
        ),
        DeclareLaunchArgument(
            "output",
            default_value="screen",
            description="节点输出位置。screen 用于调试，log 可让总 bringup 终端更干净。",
        ),
        Node(
            package="rslidar_sdk",
            namespace="rslidar_sdk",
            executable="rslidar_sdk_node",
            name="rslidar_sdk_node",
            output=output,
            parameters=[{"config_path": rslidar_config}],
        ),
        Node(
            package="rsairy_to_livox_bridge",
            executable="rsairy_to_livox_bridge_node",
            name="rsairy_to_livox_bridge",
            output=output,
            parameters=[bridge_config],
        ),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="laser_mapping",
            output=output,
            parameters=[fastlio_config],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_cfg],
            output=output,
            condition=IfCondition(rviz),
        ),
    ])
