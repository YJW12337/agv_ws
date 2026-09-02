import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    fast_lio_share = get_package_share_directory("fast_lio")

    upstream_launch = os.path.join(share_dir, "launch", "nav2_teaser_bringup_launch.py")
    default_session_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share_dir)))),
        "mapping_sessions", "2026-07-18_14-39-09",
    )
    default_teaser_config = os.path.join(share_dir, "config", "teaser_feature_relocalization.yaml")
    default_nav2_params = os.path.join(share_dir, "config", "nav2_teaser_wheel_odom_params.yaml")
    default_nav_to_pose_bt_xml = os.path.join(
        share_dir, "behavior_trees", "navigate_to_pose_navfn_with_controller_reset.xml"
    )
    default_rslidar_config = os.path.join(
        fast_lio_share, "config", "rslidar_rsairy_fastlio_navigation_local_avoidance.yaml"
    )
    default_fastlio_config = os.path.join(
        fast_lio_share, "config", "rsairy_navigation_local_avoidance.yaml"
    )

    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    teaser_config = LaunchConfiguration("teaser_config")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    nav_to_pose_bt_xml = LaunchConfiguration("nav_to_pose_bt_xml")
    rslidar_config = LaunchConfiguration("rslidar_config")
    fastlio_config = LaunchConfiguration("fastlio_config")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_footprint_frame = LaunchConfiguration("base_footprint_frame")
    base_link_frame = LaunchConfiguration("base_link_frame")
    imu_frame = LaunchConfiguration("imu_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz = LaunchConfiguration("rviz")
    start_base_footprint_tf = LaunchConfiguration("start_base_footprint_tf")
    base_footprint_to_base_x = LaunchConfiguration("base_footprint_to_base_x")
    base_footprint_to_base_y = LaunchConfiguration("base_footprint_to_base_y")
    base_footprint_to_base_z = LaunchConfiguration("base_footprint_to_base_z")
    base_footprint_to_base_roll = LaunchConfiguration("base_footprint_to_base_roll")
    base_footprint_to_base_pitch = LaunchConfiguration("base_footprint_to_base_pitch")
    base_footprint_to_base_yaw = LaunchConfiguration("base_footprint_to_base_yaw")
    start_robot_description = LaunchConfiguration("start_robot_description")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_teaser = LaunchConfiguration("start_teaser")
    start_nav2 = LaunchConfiguration("start_nav2")
    log_level = LaunchConfiguration("log_level")
    aux_output = LaunchConfiguration("aux_output")
    teaser_output = LaunchConfiguration("teaser_output")

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value=default_session_dir,
            description="包含 poses_optimized.txt、keyframes、red_yellow_removed_map.pcd 和 Nav2 静态图的建图 session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([session_dir, "raycast_occupancy_grid.yaml"]),
            description="Nav2 map_server 加载的 raycast 占用栅格图 yaml。",
        ),
        DeclareLaunchArgument("teaser_config", default_value=default_teaser_config),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value=default_nav2_params,
            description="轮速 odom 专用 Nav2 参数文件，默认读取 /odom 和 base_footprint。",
        ),
        DeclareLaunchArgument(
            "nav_to_pose_bt_xml",
            default_value=default_nav_to_pose_bt_xml,
            description="与 GridBased Navfn 参数匹配的定点导航行为树。",
        ),
        DeclareLaunchArgument("rslidar_config", default_value=default_rslidar_config),
        DeclareLaunchArgument("fastlio_config", default_value=default_fastlio_config),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument(
            "base_footprint_frame",
            default_value="base_footprint",
            description="轮速 odom 消息和 TF 的 child frame。",
        ),
        DeclareLaunchArgument("base_link_frame", default_value="base_link"),
        DeclareLaunchArgument("imu_frame", default_value="imu_link"),
        DeclareLaunchArgument("lidar_frame", default_value="imu_link"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "start_base_footprint_tf",
            default_value="true",
            description="补齐 base_footprint->base_link 静态 TF，使轮速 odom 能接到 IMU/LiDAR。",
        ),
        DeclareLaunchArgument("base_footprint_to_base_x", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_y", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_z", default_value="0.19"),
        DeclareLaunchArgument("base_footprint_to_base_roll", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_pitch", default_value="0.0"),
        DeclareLaunchArgument("base_footprint_to_base_yaw", default_value="0.0"),
        DeclareLaunchArgument("start_robot_description", default_value="true"),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument("start_teaser", default_value="true"),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="warn"),
        DeclareLaunchArgument("aux_output", default_value="log"),
        DeclareLaunchArgument("teaser_output", default_value="screen"),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="wheel_base_footprint_to_base_link",
            arguments=[
                "--x", base_footprint_to_base_x,
                "--y", base_footprint_to_base_y,
                "--z", base_footprint_to_base_z,
                "--roll", base_footprint_to_base_roll,
                "--pitch", base_footprint_to_base_pitch,
                "--yaw", base_footprint_to_base_yaw,
                "--frame-id", base_footprint_frame,
                "--child-frame-id", base_link_frame,
            ],
            output=aux_output,
            condition=IfCondition(start_base_footprint_tf),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(upstream_launch),
            launch_arguments={
                "session_dir": session_dir,
                "map": map_yaml,
                "nav2_params_file": nav2_params_file,
                "nav_to_pose_bt_xml": nav_to_pose_bt_xml,
                "teaser_config": teaser_config,
                "rslidar_config": rslidar_config,
                "fastlio_config": fastlio_config,
                "pointcloud_topic": pointcloud_topic,
                "local_obstacle_input_topic": pointcloud_topic,
                "local_obstacle_height_reference_frame": base_footprint_frame,
                "local_obstacle_min_height": "0.45",
                "local_obstacle_max_height": "0.60",
                "map_frame": map_frame,
                "odom_frame": odom_frame,
                "base_frame": base_footprint_frame,
                "imu_frame": imu_frame,
                "lidar_frame": lidar_frame,
                "use_sim_time": use_sim_time,
                "rviz": rviz,
                "start_robot_description": start_robot_description,
                "start_fastlio": start_fastlio,
                "start_odom_bridge": "true",
                "odom_bridge_enable_odom_input": "false",
                "odom_bridge_publish_tf": "false",
                "odom_bridge_publish_odom": "false",
                "republish_body_cloud": "true",
                "source_already_ros_frame": "true",
                "start_teaser": start_teaser,
                "start_nav2": start_nav2,
                "start_local_obstacle_filter": start_nav2,
                "log_level": log_level,
                "aux_output": aux_output,
                "teaser_output": teaser_output,
            }.items(),
        ),
    ])
