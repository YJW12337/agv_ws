import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav2_share = get_package_share_directory("fastlio_nav2_localization")
    robot_share = get_package_share_directory("fastlio_robot_description")
    fast_lio_share = get_package_share_directory("fast_lio")

    default_plus_z_config = os.path.join(nav2_share, "config", "axis_diag_plus_z_odom_bridge.yaml")
    default_minus_z_config = os.path.join(nav2_share, "config", "axis_diag_minus_z_odom_bridge.yaml")
    default_rviz_config = os.path.join(nav2_share, "rviz", "fastlio_axis_diagnostics.rviz")
    default_robot_launch = os.path.join(robot_share, "launch", "robot_state_publisher_launch.py")
    default_fastlio_launch = os.path.join(fast_lio_share, "launch", "rsairy_mapping.launch.py")
    default_rslidar_config = os.path.join(
        fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation.yaml"
    )
    default_fastlio_config = os.path.join(fast_lio_share, "config", "rsairy.yaml")

    plus_z_config = LaunchConfiguration("plus_z_config")
    minus_z_config = LaunchConfiguration("minus_z_config")
    axis_rviz = LaunchConfiguration("axis_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    start_robot_description = LaunchConfiguration("start_robot_description")
    start_fastlio = LaunchConfiguration("start_fastlio")
    rslidar_config = LaunchConfiguration("rslidar_config")
    fastlio_config = LaunchConfiguration("fastlio_config")

    return LaunchDescription([
        DeclareLaunchArgument(
            "plus_z_config",
            default_value=default_plus_z_config,
            description="+Z 前向诊断桥接参数文件。",
        ),
        DeclareLaunchArgument(
            "minus_z_config",
            default_value=default_minus_z_config,
            description="-Z 前向诊断桥接参数文件。",
        ),
        DeclareLaunchArgument("axis_rviz", default_value="true", description="启动坐标轴诊断 RViz。"),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz_config, description="坐标轴诊断 RViz 配置。"),
        DeclareLaunchArgument("start_robot_description", default_value="true"),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument("rslidar_config", default_value=default_rslidar_config),
        DeclareLaunchArgument("fastlio_config", default_value=default_fastlio_config),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(default_robot_launch),
            launch_arguments={
                "rviz": "false",
            }.items(),
            condition=IfCondition(start_robot_description),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(default_fastlio_launch),
            launch_arguments={
                "rslidar_config": rslidar_config,
                "fastlio_config": fastlio_config,
                "start_rslidar": "true",
                "rviz": "false",
            }.items(),
            condition=IfCondition(start_fastlio),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="fastlio_odom_to_base_node",
            name="axis_diag_plus_z_bridge",
            output="screen",
            parameters=[plus_z_config],
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="fastlio_odom_to_base_node",
            name="axis_diag_minus_z_bridge",
            output="screen",
            parameters=[minus_z_config],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="fastlio_axis_diagnostics_rviz",
            arguments=["-d", rviz_config],
            output="screen",
            additional_env={
                "__NV_PRIME_RENDER_OFFLOAD": "1",
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
                "__VK_LAYER_NV_optimus": "NVIDIA_only",
                "LIBGL_ALWAYS_SOFTWARE": "0",
            },
            condition=IfCondition(axis_rviz),
        ),
    ])
