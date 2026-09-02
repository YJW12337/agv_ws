"""FAST-LIO/BEVPlace 定位 + Nav2 导航的一键集成入口。"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
    lattice_filepath = LaunchConfiguration("lattice_filepath")
    nav_to_pose_bt_xml = LaunchConfiguration("nav_to_pose_bt_xml")
    rviz_config = LaunchConfiguration("rviz_config")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    bevplace_python = LaunchConfiguration("bevplace_python")
    checkpoint = LaunchConfiguration("checkpoint")
    start_localization = LaunchConfiguration("start_localization")
    start_fastlio = LaunchConfiguration("start_fastlio")
    start_local_tracking = LaunchConfiguration("start_local_tracking")
    use_imu_fusion = LaunchConfiguration("use_imu_fusion")
    start_nav2 = LaunchConfiguration("start_nav2")
    nav2_tf_wait_timeout_sec = LaunchConfiguration("nav2_tf_wait_timeout_sec")
    nav2_tf_stable_samples = LaunchConfiguration("nav2_tf_stable_samples")
    nav2_tf_max_age_sec = LaunchConfiguration("nav2_tf_max_age_sec")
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
            "lattice_filepath": lattice_filepath,
        },
        convert_types=True,
    )

    tf_remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    nav2_navigation_action = IncludeLaunchDescription(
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
    )
    nav2_tf_gate = Node(
        package="fastlio_nav2_localization",
        executable="wait_for_tf_ready_node.py",
        name="wait_for_nav2_tf_ready",
        output=output,
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "global_frame": "map",
                "parent_frame": "odom",
                "child_frame": "base_link",
                "timeout_sec": ParameterValue(nav2_tf_wait_timeout_sec, value_type=float),
                "stable_samples": ParameterValue(nav2_tf_stable_samples, value_type=int),
                "max_age_sec": ParameterValue(nav2_tf_max_age_sec, value_type=float),
                "required_file": lattice_filepath,
            }
        ],
        remappings=tf_remappings,
        condition=IfCondition(start_nav2),
    )
    nav2_lifecycle_gate = Node(
        package="fastlio_nav2_localization",
        executable="wait_for_nav2_lifecycle_ready_node.py",
        name="wait_for_nav2_lifecycle_ready",
        output="screen",
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(start_nav2),
    )
    nav2_rviz = Node(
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
    )

    def start_navigation_after_tf(event, _context):
        if event.returncode == 0:
            return [
                LogInfo(msg="map/odom -> base_link TF 链已稳定，开始启动 Nav2 navigation。"),
                nav2_navigation_action,
                nav2_lifecycle_gate,
            ]
        return [LogInfo(msg="[ERROR] 导航前置检查失败，已阻止 Nav2 navigation 启动；请检查 TF 和 lattice 文件。")]

    def start_rviz_after_nav2(event, _context):
        if event.returncode == 0:
            return [LogInfo(msg="Nav2 已全部 active，启动 RViz，现可安全发送 Goal。"), nav2_rviz]
        return [LogInfo(msg="[ERROR] Nav2 未全部进入 active，RViz Goal 未开放。")]

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions/2026-07-13",
            description="包含栅格图、轨迹、关键帧和 BEVPlace 数据库的建图 session。",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution(
                [session_dir, "raycast_occupancy_grid.yaml"]
            ),
            description="map_server 加载的 raycast 占用栅格图 YAML。",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(
                localization_share, "config", "nav2_teaser_wheel_odom_params.yaml"
            ),
            description="Nav2 参数文件；默认使用轮速 odom + base_footprint，可显式指定回退 Smac Lattice。",
        ),
        DeclareLaunchArgument(
            "lattice_filepath",
            default_value=os.path.join(
                localization_share,
                "config",
                "lattice",
                "5cm_resolution",
                "0.5m_turning_radius",
                "diff",
                "output.json",
            ),
            description="随 fastlio_nav2_localization 安装的差速 Smac Lattice 运动原语。",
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
        DeclareLaunchArgument(
            "use_imu_fusion",
            default_value="false",
            description="启动 robot_localization EKF 融合轮速 + 雷达 IMU。"
            "启用时需把底盘 turn_on_robot 以 publish_tf:=false 启动。",
        ),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument(
            "nav2_tf_wait_timeout_sec",
            default_value="60.0",
            description="等待 map/odom->base_link 完整 TF 链的最长时间；超时后不启动 navigation。",
        ),
        DeclareLaunchArgument("nav2_tf_stable_samples", default_value="5"),
        DeclareLaunchArgument("nav2_tf_max_age_sec", default_value="0.3"),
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
                        "use_imu_fusion": use_imu_fusion,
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
        nav2_tf_gate,
        RegisterEventHandler(
            OnProcessExit(
                target_action=nav2_tf_gate,
                on_exit=start_navigation_after_tf,
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=nav2_lifecycle_gate,
                on_exit=start_rviz_after_nav2,
            )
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
    ])
