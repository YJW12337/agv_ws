import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav2_share = get_package_share_directory("fastlio_nav2_localization")
    robot_share = get_package_share_directory("fastlio_robot_description")
    fast_lio_share = get_package_share_directory("fast_lio")

    default_relocalization_config = os.path.join(nav2_share, "config", "pcd_relocalization.yaml")
    default_odom_bridge_config = os.path.join(nav2_share, "config", "fastlio_odom_bridge.yaml")
    default_rviz_config = os.path.join(nav2_share, "rviz", "fastlio_nav2_relocalization.rviz")
    default_robot_launch = os.path.join(robot_share, "launch", "robot_state_publisher_launch.py")
    default_fastlio_launch = os.path.join(fast_lio_share, "launch", "rsairy_mapping.launch.py")
    default_rslidar_config = os.path.join(
        fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation.yaml"
    )
    default_fastlio_config = os.path.join(fast_lio_share, "config", "rsairy.yaml")

    session_dir = LaunchConfiguration("session_dir")
    relocalization_config = LaunchConfiguration("relocalization_config")
    odom_bridge_config = LaunchConfiguration("odom_bridge_config")
    min_overlap_ratio = LaunchConfiguration("min_overlap_ratio")
    localization_rviz = LaunchConfiguration("localization_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    start_robot_description = LaunchConfiguration("start_robot_description")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_odom_bridge = LaunchConfiguration("start_odom_bridge")
    start_relocalization = LaunchConfiguration("start_relocalization")
    rslidar_config = LaunchConfiguration("rslidar_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    navigation_log_name = LaunchConfiguration("navigation_log_name")
    navigation_log_dir = PathJoinSubstitution([session_dir, "导航log", navigation_log_name])

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-06-05",
            description="包含 poses_optimized.txt、keyframes 和 red_yellow_removed_map.pcd 的建图 session。",
        ),
        DeclareLaunchArgument(
            "relocalization_config",
            default_value=default_relocalization_config,
            description="PCD 重定位参数文件。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_config",
            default_value=default_odom_bridge_config,
            description="FAST-LIO odom -> base_link 桥接参数文件。",
        ),
        DeclareLaunchArgument(
            "min_overlap_ratio",
            default_value="0.25",
            description="GICP/NDT 双向 overlap 发布门槛；初始定位默认走 top-50 + 多帧投票。",
        ),
        DeclareLaunchArgument("localization_rviz", default_value="true", description="启动 RViz 查看重定位效果。"),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz_config, description="RViz 配置。"),
        DeclareLaunchArgument("start_robot_description", default_value="true"),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument("start_odom_bridge", default_value="true"),
        DeclareLaunchArgument("start_relocalization", default_value="true"),
        DeclareLaunchArgument("rslidar_config", default_value=default_rslidar_config),
        DeclareLaunchArgument("fastlio_config", default_value=default_fastlio_config),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=datetime.now().strftime("%Y-%m-%d_%H-%M-%S"),
            description="当前地图下导航日志的时间目录名。",
        ),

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
                "output_dir": navigation_log_dir,
            }.items(),
            condition=IfCondition(start_fastlio),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="fastlio_odom_to_base_node",
            name="fastlio_odom_to_base_node",
            output="screen",
            parameters=[
                odom_bridge_config,
                {
                    "publish_tf": True,
                    "publish_odom": True,
                    "republish_body_cloud": True,
                },
            ],
            condition=IfCondition(start_odom_bridge),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="pcd_relocalization_node",
            name="pcd_relocalization_node",
            output="screen",
            parameters=[
                relocalization_config,
                {
                    "session_dir": session_dir,
                    "pointcloud_topic": "/cloud_registered_imu",
                    "map_frame": "map",
                    "odom_frame": "odom",
                    "base_frame": "base_link",
                    "lidar_frame": "imu_link",
                    "source_already_ros_frame": True,
                    "min_overlap_ratio": ParameterValue(min_overlap_ratio, value_type=float),
                },
            ],
            condition=IfCondition(start_relocalization),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="fastlio_nav2_relocalization_rviz",
            arguments=["-d", rviz_config],
            output="screen",
            additional_env={
                "__NV_PRIME_RENDER_OFFLOAD": "1",
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
                "__VK_LAYER_NV_optimus": "NVIDIA_only",
                "LIBGL_ALWAYS_SOFTWARE": "0",
            },
            condition=IfCondition(localization_rviz),
        ),
    ])
