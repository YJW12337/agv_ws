"""RSAIRY/FAST-LIO + BEVPlace++ A_all + Nav2 一键导航链路。"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    package_prefix = get_package_prefix("fastlio_nav2_localization")
    workspace_root = os.path.dirname(os.path.dirname(package_prefix))

    base_bringup = os.path.join(share_dir, "launch", "nav2_teaser_bringup_launch.py")
    config = LaunchConfiguration("config")
    local_tracking_config = LaunchConfiguration("local_tracking_config")
    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    bevplace_python = LaunchConfiguration("bevplace_python")
    checkpoint = LaunchConfiguration("checkpoint")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_nav2 = LaunchConfiguration("start_nav2")
    start_local_tracking = LaunchConfiguration("start_local_tracking")
    # 内层 nav2_teaser bringup 使用 rviz 参数关闭自身 RViz；这里必须使用独立参数，避免被内层覆盖。
    bevplace_rviz = LaunchConfiguration("bevplace_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    navigation_log_name = LaunchConfiguration("navigation_log_name")

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-07-13",
            description="包含 A_all descriptor、全局 PCD 和 Nav2 栅格图的 mapping session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([session_dir, "elevation_nav2_static_map.yaml"]),
            description="Nav2 静态地图 YAML。",
        ),
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(share_dir, "config", "bevplace_relocalization.yaml"),
            description="BEVPlace 检索和 small_gicp verifier 参数。",
        ),
        DeclareLaunchArgument(
            "local_tracking_config",
            default_value=os.path.join(share_dir, "config", "teaser_feature_relocalization.yaml"),
            description="poses_optimized 局部跟踪和 small_gicp 参数。",
        ),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument(
            "bevplace_python",
            default_value=os.path.join(workspace_root, ".venv", "bevplace", "bin", "python"),
            description="包含 CUDA PyTorch、rclpy 的 Python。",
        ),
        DeclareLaunchArgument(
            "checkpoint",
            default_value=os.path.join(workspace_root, "CNN_weight", "model_best.pth.tar"),
            description="BEVPlace++ 模型权重。",
        ),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument(
            "start_local_tracking",
            default_value="true",
            description="BEVPlace 或人工初值成功后，启动 poses_optimized + odom prior + GICP 局部跟踪。",
        ),
        DeclareLaunchArgument(
            "bevplace_rviz",
            default_value="true",
            description="是否启动 BEVPlace 专用 RViz。",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(share_dir, "rviz", "fastlio_nav2_bevplace.rviz"),
        ),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=datetime.now().strftime("%Y-%m-%d_%H-%M-%S"),
            description="当前地图下本轮导航日志的时间目录名。",
        ),

        # 复用已经验证过的 direct RSAIRY -> FAST-LIO、odom bridge、Nav2 启动骨架，关闭 TEASER 防止抢占 map->odom。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_bringup),
            launch_arguments={
                "session_dir": session_dir,
                "map": map_yaml,
                "pointcloud_topic": pointcloud_topic,
                "start_fastlio": start_fastlio,
                "start_teaser": "false",
                "start_nav2": start_nav2,
                "rviz": "false",
                "navigation_log_name": navigation_log_name,
            }.items(),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="bevplace_relocalization_node.py",
            name="bevplace_relocalization_node",
            prefix=bevplace_python,
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "bev_database_dir": "bevplace_prepared_accum2/A_all",
                    "bev_variant": "A_all",
                    "checkpoint": ParameterValue(checkpoint, value_type=str),
                    "pointcloud_topic": pointcloud_topic,
                    "publish_map_to_odom": False,
                    "allow_unverified_publish": False,
                    "auto_retry_until_localized": True,
                    "require_local_tracking_accept": True,
                    "local_tracking_status_topic": "/fastlio_nav2/bevplace/local_tracking/status",
                },
            ],
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="bevplace_registration_verifier_node",
            name="bevplace_registration_verifier_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "registration_backend": "small_gicp",
                    # verifier 只验证 BEVPlace 全局候选并发布种子，不与局部跟踪节点争抢 map->odom。
                    "publish_map_to_odom": False,
                    "enable_manual_initial_pose": False,
                    "publish_localization_seed": True,
                    "localization_seed_topic": "/fastlio_nav2/bevplace/local_tracking_seed",
                },
            ],
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="teaser_feature_relocalization_node",
            name="teaser_feature_relocalization_node",
            output="screen",
            parameters=[
                local_tracking_config,
                {
                    "session_dir": session_dir,
                    "pointcloud_topic": pointcloud_topic,
                    "map_frame": "map",
                    "odom_frame": "odom",
                    "base_frame": "base_link",
                    "lidar_frame": "imu_link",
                    "source_already_ros_frame": True,
                    # BEVPlace 负责全局召回；该节点只等待人工/BEVPlace 种子并做局部跟踪。
                    "enable_initial_global_search": False,
                    "enable_local_tracking": True,
                    "enable_manual_initial_pose": True,
                    "manual_initial_pose_topic": "/initialpose",
                    "external_initial_pose_topic": "/fastlio_nav2/bevplace/local_tracking_seed",
                    "external_initial_pose_transient_local": True,
                    "status_topic": "/fastlio_nav2/bevplace/local_tracking/status",
                    "local_submap_topic": "/fastlio_nav2/bevplace/local_tracking/local_submap",
                    "target_submap_topic": "/fastlio_nav2/bevplace/local_tracking/target_submap",
                    "aligned_submap_topic": "/fastlio_nav2/bevplace/local_tracking/aligned_submap",
                },
            ],
            condition=IfCondition(start_local_tracking),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="fastlio_nav2_bevplace_nav2_rviz",
            arguments=["-d", rviz_config],
            output="screen",
            additional_env={
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
                "LIBGL_ALWAYS_SOFTWARE": "0",
                "OGRE_RTT_MODE": "FBO",
            },
            condition=IfCondition(bevplace_rviz),
        ),
    ])
