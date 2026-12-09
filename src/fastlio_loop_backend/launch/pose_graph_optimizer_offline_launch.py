import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")
    poses_file = LaunchConfiguration("poses_file")
    loop_edges_file = LaunchConfiguration("loop_edges_file")
    output_poses_file = LaunchConfiguration("output_poses_file")
    used_loop_edges_file = LaunchConfiguration("used_loop_edges_file")
    pruned_loop_edges_file = LaunchConfiguration("pruned_loop_edges_file")
    residuals_file = LaunchConfiguration("residuals_file")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "pose_graph_optimizer_offline.yaml"),
            description="Offline pose graph optimizer parameter file.",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="Mapping session directory containing poses_raw.txt and loop edges.",
        ),
        # 文件名的默认值对齐 bevplace_offline_loop_launch.py —— 这样只给 session_dir
        # 就能接着上次 BEVPlace 已生成的 verified 回环边重跑优化, 不必重跑 GPU 检索。
        DeclareLaunchArgument(
            "poses_file", default_value="poses_raw.txt",
            description="原始位姿文件 (相对 session_dir)."),
        DeclareLaunchArgument(
            "loop_edges_file", default_value="loop_edges_bevplace_A_all_verified.txt",
            description="回环边文件 (相对 session_dir)."),
        DeclareLaunchArgument(
            "output_poses_file", default_value="poses_optimized.txt",
            description="优化后位姿输出文件 (相对 session_dir)."),
        DeclareLaunchArgument(
            "used_loop_edges_file", default_value="loop_edges_bevplace_A_all_used.txt",
            description="实际进入优化的回环边 (相对 session_dir)."),
        DeclareLaunchArgument(
            "pruned_loop_edges_file", default_value="loop_edges_bevplace_A_all_pruned.txt",
            description="被过滤掉的回环边 (相对 session_dir)."),
        DeclareLaunchArgument(
            "residuals_file", default_value="loop_edges_bevplace_A_all_residuals.txt",
            description="优化后回环残差 (相对 session_dir)."),
        Node(
            package="fastlio_loop_backend",
            executable="pose_graph_optimizer_offline_node",
            name="pose_graph_optimizer_offline_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "poses_file": poses_file,
                    "loop_edges_file": loop_edges_file,
                    "output_poses_file": output_poses_file,
                    "used_loop_edges_file": used_loop_edges_file,
                    "pruned_loop_edges_file": pruned_loop_edges_file,
                    "residuals_file": residuals_file,
                },
            ],
        ),
    ])
