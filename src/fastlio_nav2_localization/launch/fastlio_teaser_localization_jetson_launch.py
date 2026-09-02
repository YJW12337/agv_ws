import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    fast_lio_share = get_package_share_directory("fast_lio")

    upstream_launch = os.path.join(share_dir, "launch", "fastlio_teaser_localization_launch.py")
    default_fastlio_config = os.path.join(fast_lio_share, "config", "rsairy.yaml")
    default_teaser_config = os.path.join(share_dir, "config", "teaser_feature_relocalization_jetson.yaml")
    default_rslidar_config = os.path.join(
        fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation.yaml"
    )

    session_dir = LaunchConfiguration("session_dir")
    rslidar_config = LaunchConfiguration("rslidar_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    teaser_config = LaunchConfiguration("teaser_config")
    map_yaml = LaunchConfiguration("map")
    fastlio_odom_topic = LaunchConfiguration("fastlio_odom_topic")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    imu_frame = LaunchConfiguration("imu_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    base_to_imu_source = LaunchConfiguration("base_to_imu_source")
    source_already_ros_frame = LaunchConfiguration("source_already_ros_frame")
    rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    start_robot_description = LaunchConfiguration("start_robot_description")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_odom_bridge = LaunchConfiguration("start_odom_bridge")
    odom_bridge_enable_odom_input = LaunchConfiguration("odom_bridge_enable_odom_input")
    odom_bridge_publish_tf = LaunchConfiguration("odom_bridge_publish_tf")
    odom_bridge_publish_odom = LaunchConfiguration("odom_bridge_publish_odom")
    odom_bridge_output_odom_topic = LaunchConfiguration("odom_bridge_output_odom_topic")
    start_teaser = LaunchConfiguration("start_teaser")
    start_map_server = LaunchConfiguration("start_map_server")

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-06-12_15-29-00",
            description="包含 poses_optimized.txt、keyframes 和 red_yellow_removed_map.pcd 的建图 session。",
        ),
        DeclareLaunchArgument("rslidar_config", default_value=default_rslidar_config, description="RSAIRY 直连导航驱动参数文件。"),
        DeclareLaunchArgument(
            "fastlio_config",
            default_value=default_fastlio_config,
            description="RSAIRY 原生点云 FAST-LIO 参数文件。",
        ),
        DeclareLaunchArgument(
            "teaser_config",
            default_value=default_teaser_config,
            description="Jetson 均衡 TEASER/GICP 参数文件：提高点云密度并限制 GICP 线程。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([session_dir, "raycast_occupancy_grid.yaml"]),
            description="RViz /map 显示使用的 Nav2 静态地图 yaml（raycast 占用栅格图）。",
        ),
        DeclareLaunchArgument("fastlio_odom_topic", default_value="/Odometry"),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("imu_frame", default_value="imu_link"),
        DeclareLaunchArgument("lidar_frame", default_value="imu_link"),
        DeclareLaunchArgument("base_to_imu_source", default_value="tf"),
        DeclareLaunchArgument("source_already_ros_frame", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true", description="默认启动 RViz 观察定位状态；性能压测时可手动设 false。"),
        DeclareLaunchArgument("start_robot_description", default_value="true"),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument("start_odom_bridge", default_value="true"),
        DeclareLaunchArgument("odom_bridge_enable_odom_input", default_value="true"),
        DeclareLaunchArgument("odom_bridge_publish_tf", default_value="true"),
        DeclareLaunchArgument("odom_bridge_publish_odom", default_value="true"),
        DeclareLaunchArgument("odom_bridge_output_odom_topic", default_value="/fastlio_nav2/odom"),
        DeclareLaunchArgument("start_teaser", default_value="true"),
        DeclareLaunchArgument("start_map_server", default_value="true", description="启动 Nav2 map_server 发布 /map 给 RViz。"),

        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="log",
            parameters=[
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "yaml_filename": ParameterValue(map_yaml, value_type=str),
                },
            ],
            condition=IfCondition(start_map_server),
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map_server",
            output="log",
            parameters=[
                {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                {"autostart": True},
                {"node_names": ["map_server"]},
            ],
            condition=IfCondition(start_map_server),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(upstream_launch),
            launch_arguments={
                "session_dir": session_dir,
                "rslidar_config": rslidar_config,
                "fastlio_config": fastlio_config,
                "teaser_config": teaser_config,
                "fastlio_odom_topic": fastlio_odom_topic,
                "pointcloud_topic": pointcloud_topic,
                "map_frame": map_frame,
                "odom_frame": odom_frame,
                "base_frame": base_frame,
                "imu_frame": imu_frame,
                "lidar_frame": lidar_frame,
                "base_to_imu_source": base_to_imu_source,
                "republish_body_cloud": "true",
                "source_already_ros_frame": source_already_ros_frame,
                "rviz": rviz,
                "start_robot_description": start_robot_description,
                "start_fastlio": start_fastlio,
                "start_odom_bridge": start_odom_bridge,
                "odom_bridge_enable_odom_input": odom_bridge_enable_odom_input,
                "odom_bridge_publish_tf": odom_bridge_publish_tf,
                "odom_bridge_publish_odom": odom_bridge_publish_odom,
                "odom_bridge_output_odom_topic": odom_bridge_output_odom_topic,
                "start_teaser": start_teaser,
            }.items(),
        ),
    ])
