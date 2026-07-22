"""FAST-LIO/BEVPlace 定位 + Nav2 导航的一键集成入口。"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_share = get_package_share_directory("fastlio_nav2_bringup")
    localization_share = get_package_share_directory("fastlio_nav2_localization")
    nav2_share = get_package_share_directory("nav2_bringup")
    workspace_root = os.path.dirname(
        os.path.dirname(get_package_prefix("fastlio_nav2_bringup"))
    )

    localization_launch = os.path.join(
        localization_share, "launch", "nav2_bevplace_bringup_launch.py"
    )
    navigation_launch = os.path.join(nav2_share, "launch", "navigation_launch.py")

    session_dir = LaunchConfiguration("session_dir")
    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    nav_to_pose_bt_xml = LaunchConfiguration("nav_to_pose_bt_xml")
    rviz_config = LaunchConfiguration("rviz_config")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    bevplace_python = LaunchConfiguration("bevplace_python")
    checkpoint = LaunchConfiguration("checkpoint")
    start_localization = LaunchConfiguration("start_localization")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_local_tracking = LaunchConfiguration("start_local_tracking")
    start_nav2 = LaunchConfiguration("start_nav2")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    output = LaunchConfiguration("output")
    rviz = LaunchConfiguration("rviz")
    enable_nav2_diagnostics = LaunchConfiguration("enable_nav2_diagnostics")
    diagnostics_config = LaunchConfiguration("diagnostics_config")
    navigation_log_name = LaunchConfiguration("navigation_log_name")
    diagnostics_output_dir = PathJoinSubstitution(
        [session_dir, "导航log", navigation_log_name, "nav2_diagnostics"]
    )

    # 把安装目录中的自定义行为树写入临时参数文件，避免配置中出现机器相关绝对路径。
    configured_nav2_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            "default_nav_to_pose_bt_xml": nav_to_pose_bt_xml,
        },
        convert_types=True,
    )

    tf_remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-07-13",
            description="包含栅格图、轨迹、关键帧和 BEVPlace 数据库的建图 session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution(
                [session_dir, "elevation_nav2_static_map.yaml"]
            ),
            description="map_server 加载的静态地图 YAML。",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(bringup_share, "config", "nav2_params.yaml"),
            description="本包维护的 Nav2 参数文件。",
        ),
        DeclareLaunchArgument(
            "nav_to_pose_bt_xml",
            default_value=os.path.join(
                bringup_share,
                "behavior_trees",
                "navigate_to_pose_with_controller_reset.xml",
            ),
            description="定点导航行为树，保持 FollowPath 连续运行并由 Nav2 处理 Goal 抢占。",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(bringup_share, "rviz", "navigation.rviz"),
            description="同时显示 Nav2 与 BEVPlace 调试话题的 RViz 配置。",
        ),
        DeclareLaunchArgument("pointcloud_topic", default_value="/cloud_registered_imu"),
        DeclareLaunchArgument(
            "bevplace_python",
            default_value=os.path.join(
                workspace_root,
                ".venv",
                "bevplace",
                "bin",
                "python",
            ),
            description="包含 CUDA PyTorch 和 rclpy 的 BEVPlace Python。",
        ),
        DeclareLaunchArgument(
            "checkpoint",
            default_value=os.path.join(workspace_root, "CNN_weight", "model_best.pth.tar"),
            description="BEVPlace++ 模型权重。",
        ),
        DeclareLaunchArgument(
            "start_localization",
            default_value="true",
            description="包含现有 FAST-LIO/BEVPlace 定位链路。",
        ),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument("start_local_tracking", default_value="true"),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_respawn", default_value="false"),
        DeclareLaunchArgument("log_level", default_value="warn"),
        DeclareLaunchArgument("output", default_value="log"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "enable_nav2_diagnostics",
            default_value="true",
            description="持久化记录 Nav2 action、速度、TF age 和关键错误。",
        ),
        DeclareLaunchArgument(
            "diagnostics_config",
            default_value=os.path.join(
                bringup_share, "config", "nav2_diagnostics_logger.yaml"
            ),
            description="Nav2 诊断记录参数。",
        ),
        DeclareLaunchArgument(
            "navigation_log_name",
            default_value=datetime.now().strftime("%Y-%m-%d_%H-%M-%S"),
            description="当前地图下本轮导航日志的时间目录名。",
        ),

        # 定位包独占 map->odom 和 odom->base_link；关闭其内部 Nav2/RViz，避免重复启动。
        GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(localization_launch),
                    launch_arguments={
                        "session_dir": session_dir,
                        "map": map_yaml,
                        "pointcloud_topic": pointcloud_topic,
                        "bevplace_python": bevplace_python,
                        "checkpoint": checkpoint,
                        "start_fastlio": start_fastlio,
                        "start_nav2": "false",
                        "start_local_tracking": start_local_tracking,
                        "bevplace_rviz": "false",
                        "navigation_log_name": navigation_log_name,
                    }.items(),
                ),
            ],
            condition=IfCondition(start_localization),
        ),

        # 不启动 AMCL；map->odom 由 BEVPlace 种子驱动的局部跟踪节点发布。
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output=output,
            parameters=[
                params_file,
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "yaml_filename": ParameterValue(map_yaml, value_type=str),
                },
            ],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=tf_remappings,
            condition=IfCondition(start_nav2),
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output=output,
            parameters=[
                {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                {"autostart": ParameterValue(autostart, value_type=bool)},
                {"node_names": ["map_server"]},
            ],
            arguments=["--ros-args", "--log-level", log_level],
            condition=IfCondition(start_nav2),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation_launch),
            launch_arguments={
                "namespace": "",
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "params_file": configured_nav2_params,
                # Nav2 Humble 的 Python 表达式要求使用该布尔字符串形式。
                "use_composition": "False",
                "use_respawn": use_respawn,
                "container_name": "nav2_container",
                "log_level": log_level,
            }.items(),
            condition=IfCondition(start_nav2),
        ),
        Node(
            package="fastlio_nav2_bringup",
            executable="nav2_diagnostics_logger_node.py",
            name="nav2_diagnostics_logger_node",
            output=output,
            parameters=[
                diagnostics_config,
                {
                    "output_dir": diagnostics_output_dir,
                    "cloud_topic": pointcloud_topic,
                },
            ],
            condition=IfCondition(enable_nav2_diagnostics),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="fastlio_nav2_navigation_rviz",
            arguments=["-d", rviz_config],
            output=output,
            additional_env={
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
                "LIBGL_ALWAYS_SOFTWARE": "0",
                "OGRE_RTT_MODE": "FBO",
            },
            condition=IfCondition(rviz),
        ),
    ])
