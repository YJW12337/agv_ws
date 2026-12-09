import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_nav2_localization")
    robot_share = get_package_share_directory("fastlio_robot_description")
    default_config = os.path.join(share_dir, "config", "bevplace_relocalization.yaml")
    default_rviz_config = os.path.join(share_dir, "rviz", "fastlio_nav2_bevplace.rviz")
    default_robot_launch = os.path.join(robot_share, "launch", "robot_state_publisher_launch.py")

    config = LaunchConfiguration("config")
    robot_launch = LaunchConfiguration("robot_launch")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    start_robot_description = LaunchConfiguration("start_robot_description")
    session_dir = LaunchConfiguration("session_dir")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    publish_map_to_odom = LaunchConfiguration("publish_map_to_odom")
    allow_unverified_publish = LaunchConfiguration("allow_unverified_publish")
    start_verifier = LaunchConfiguration("start_verifier")
    verifier_publish_map_to_odom = LaunchConfiguration("verifier_publish_map_to_odom")
    registration_backend = LaunchConfiguration("registration_backend")
    min_ransac_inliers = LaunchConfiguration("min_ransac_inliers")
    min_ransac_inlier_ratio = LaunchConfiguration("min_ransac_inlier_ratio")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("robot_launch", default_value=default_robot_launch, description="机器人 URDF/TF 启动文件。"),
        DeclareLaunchArgument(
            "start_robot_description",
            default_value="true",
            description="启动 robot_state_publisher 发布车体模型和静态 TF。",
        ),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=default_rviz_config,
            description="BEVPlace++ 专用 RViz 配置。",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-06-12_15-29-00",
            description="包含 BEVPlace++ database 和 FAST-LIO session 产物的目录。",
        ),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument("publish_map_to_odom", default_value="false"),
        DeclareLaunchArgument("allow_unverified_publish", default_value="false"),
        DeclareLaunchArgument("start_verifier", default_value="true"),
        DeclareLaunchArgument("verifier_publish_map_to_odom", default_value="false"),
        DeclareLaunchArgument("registration_backend", default_value="small_gicp"),
        DeclareLaunchArgument(
            "min_ransac_inliers",
            default_value="12",
            description="BEVPlace++ local_feat RANSAC 最小内点数。",
        ),
        DeclareLaunchArgument(
            "min_ransac_inlier_ratio",
            default_value="0.20",
            description="BEVPlace++ local_feat RANSAC 最小内点比例。",
        ),
        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(robot_launch),
                    launch_arguments={"rviz": "false"}.items(),
                ),
            ],
            scoped=True,
            condition=IfCondition(start_robot_description),
        ),
        Node(
            package="fastlio_nav2_localization",
            executable="bevplace_relocalization_node.py",
            name="bevplace_relocalization_node",
            output="screen",
            # 崩溃自动拉起（原因见 nav2_bevplace_initial_only_launch.py 同一节点处）。
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "pointcloud_topic": pointcloud_topic,
                    "publish_map_to_odom": ParameterValue(publish_map_to_odom, value_type=bool),
                    "allow_unverified_publish": ParameterValue(allow_unverified_publish, value_type=bool),
                    "min_ransac_inliers": ParameterValue(min_ransac_inliers, value_type=int),
                    "min_ransac_inlier_ratio": ParameterValue(min_ransac_inlier_ratio, value_type=float),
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
                    "registration_backend": registration_backend,
                    "publish_map_to_odom": ParameterValue(verifier_publish_map_to_odom, value_type=bool),
                },
            ],
            condition=IfCondition(start_verifier),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="fastlio_nav2_bevplace_rviz",
            arguments=["-d", rviz_config],
            condition=IfCondition(rviz),
            output="screen",
        ),
    ])
