import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    robot_share = get_package_share_directory("fastlio_robot_description")
    fast_lio_share = get_package_share_directory("fast_lio")
    default_odom_bridge_config = os.path.join(share_dir, "config", "fastlio_odom_bridge.yaml")
    default_teaser_config = os.path.join(share_dir, "config", "teaser_feature_relocalization.yaml")
    default_rviz_config = os.path.join(share_dir, "rviz", "fastlio_nav2_relocalization.rviz")
    default_robot_launch = os.path.join(robot_share, "launch", "robot_state_publisher_launch.py")
    default_fastlio_launch = os.path.join(fast_lio_share, "launch", "rsairy_mapping.launch.py")
    default_rslidar_config = os.path.join(
        fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation.yaml"
    )
    default_fastlio_config = os.path.join(fast_lio_share, "config", "rsairy.yaml")

    odom_bridge_config = LaunchConfiguration("odom_bridge_config")
    teaser_config = LaunchConfiguration("teaser_config")
    robot_launch = LaunchConfiguration("robot_launch")
    fastlio_launch = LaunchConfiguration("fastlio_launch")
    rslidar_config = LaunchConfiguration("rslidar_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    session_dir = LaunchConfiguration("session_dir")
    fastlio_odom_topic = LaunchConfiguration("fastlio_odom_topic")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    imu_frame = LaunchConfiguration("imu_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    base_to_imu_source = LaunchConfiguration("base_to_imu_source")
    republish_body_cloud = LaunchConfiguration("republish_body_cloud")
    source_already_ros_frame = LaunchConfiguration("source_already_ros_frame")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    start_robot_description = LaunchConfiguration("start_robot_description")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_odom_bridge = LaunchConfiguration("start_odom_bridge")
    odom_bridge_enable_odom_input = LaunchConfiguration("odom_bridge_enable_odom_input")
    odom_bridge_publish_tf = LaunchConfiguration("odom_bridge_publish_tf")
    odom_bridge_publish_odom = LaunchConfiguration("odom_bridge_publish_odom")
    odom_bridge_output_odom_topic = LaunchConfiguration("odom_bridge_output_odom_topic")
    start_teaser = LaunchConfiguration("start_teaser")
    navigation_log_name = LaunchConfiguration("navigation_log_name")
    navigation_log_dir = PathJoinSubstitution([session_dir, "导航log", navigation_log_name])

    return LaunchDescription([
        DeclareLaunchArgument(
            "odom_bridge_config",
            default_value=default_odom_bridge_config,
            description="FAST-LIO odom -> base_link 桥接参数文件。",
        ),
        DeclareLaunchArgument(
            "teaser_config",
            default_value=default_teaser_config,
            description="TEASER++/GICP 重定位参数文件。",
        ),
        DeclareLaunchArgument("robot_launch", default_value=default_robot_launch, description="机器人 URDF/TF 启动文件。"),
        DeclareLaunchArgument("fastlio_launch", default_value=default_fastlio_launch, description="RSAIRY 原生 PointCloud2 + IMU 直连 FAST-LIO 启动文件。"),
        DeclareLaunchArgument("rslidar_config", default_value=default_rslidar_config, description="RSAIRY 直连导航驱动参数文件。"),
        DeclareLaunchArgument("fastlio_config", default_value=default_fastlio_config, description="RSAIRY 原生点云 FAST-LIO 参数文件。"),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-06-12_15-29-00",
            description="包含 poses_optimized.txt、keyframes 和 red_yellow_removed_map.pcd 的建图 session。",
        ),
        DeclareLaunchArgument("fastlio_odom_topic", default_value="/Odometry"),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("imu_frame", default_value="imu_link"),
        DeclareLaunchArgument("lidar_frame", default_value="imu_link"),
        DeclareLaunchArgument("base_to_imu_source", default_value="tf"),
        DeclareLaunchArgument("republish_body_cloud", default_value="true"),
        DeclareLaunchArgument("source_already_ros_frame", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true", description="启动 RViz 查看定位效果。"),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz_config, description="RViz 配置。"),
        DeclareLaunchArgument("start_robot_description", default_value="true", description="启动 robot_state_publisher 发布静态 TF。"),
        DeclareLaunchArgument("start_fastlio", default_value="true", description="启动 RSAIRY 驱动、Livox bridge 和 FAST-LIO。"),
        DeclareLaunchArgument(
            "start_odom_bridge",
            default_value="true",
            description="启动 FAST-LIO odom/点云桥接；轮速 odom 模式下可只保留点云转发。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_enable_odom_input",
            default_value="true",
            description="是否订阅 FAST-LIO /Odometry。轮速 odom 模式设为 false。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_publish_tf",
            default_value="true",
            description="是否由桥接节点发布 odom->base_link。轮速 odom 模式设为 false。",
        ),
        DeclareLaunchArgument(
            "odom_bridge_publish_odom",
            default_value="true",
            description="是否由桥接节点发布 /fastlio_nav2/odom。轮速 odom 模式设为 false。",
        ),
        DeclareLaunchArgument("odom_bridge_output_odom_topic", default_value="/fastlio_nav2/odom"),
        DeclareLaunchArgument("start_teaser", default_value="true", description="启动 TEASER++/GICP 重定位节点。"),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=datetime.now().strftime("%Y-%m-%d_%H-%M-%S"),
            description="当前地图下导航日志的时间目录名。",
        ),

        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(robot_launch),
                    launch_arguments={
                        "rviz": "false",
                    }.items(),
                ),
            ],
            scoped=True,
            condition=IfCondition(start_robot_description),
        ),
        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(fastlio_launch),
                    launch_arguments={
                        "rslidar_config": rslidar_config,
                        "fastlio_config": fastlio_config,
                        "start_rslidar": "true",
                        "rviz": "false",
                        "output_dir": navigation_log_dir,
                    }.items(),
                ),
            ],
            scoped=True,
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
                    "fastlio_odom_topic": fastlio_odom_topic,
                    "odom_frame": odom_frame,
                    "base_frame": base_frame,
                    "imu_frame": imu_frame,
                    "base_to_imu_source": base_to_imu_source,
                    "enable_odom_input": ParameterValue(odom_bridge_enable_odom_input, value_type=bool),
                    "publish_tf": ParameterValue(odom_bridge_publish_tf, value_type=bool),
                    "publish_odom": ParameterValue(odom_bridge_publish_odom, value_type=bool),
                    "output_odom_topic": odom_bridge_output_odom_topic,
                    "republish_body_cloud": ParameterValue(republish_body_cloud, value_type=bool),
                },
            ],
            condition=IfCondition(start_odom_bridge),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="teaser_feature_relocalization_node",
            name="teaser_feature_relocalization_node",
            output="screen",
            parameters=[
                teaser_config,
                {
                    "session_dir": session_dir,
                    "pointcloud_topic": pointcloud_topic,
                    "map_frame": map_frame,
                    "odom_frame": odom_frame,
                    "base_frame": base_frame,
                    "lidar_frame": lidar_frame,
                    "source_already_ros_frame": ParameterValue(source_already_ros_frame, value_type=bool),
                    # 和 RViz 默认显示项保持一致，方便直接观察匹配过程。
                    "local_submap_topic": "/fastlio_nav2/local_submap",
                    "target_submap_topic": "/fastlio_nav2/target_submap",
                    "aligned_submap_topic": "/fastlio_nav2/aligned_submap",
                },
            ],
            condition=IfCondition(start_teaser),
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
