"""默认的 BEVPlace++ 离线回环、几何验证与位姿图优化链路。"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")
    nav_prefix = get_package_prefix("fastlio_nav2_localization")
    bevplace_script = os.path.join(
        nav_prefix, "lib", "fastlio_nav2_localization", "bevplace_offline_loop.py"
    )

    session_dir = LaunchConfiguration("session_dir")
    bevplace_python = LaunchConfiguration("bevplace_python")
    checkpoint = LaunchConfiguration("checkpoint")
    config = LaunchConfiguration("config")
    optimizer_config = LaunchConfiguration("optimizer_config")
    run_optimizer = LaunchConfiguration("run_optimizer")
    source_forward_axis = LaunchConfiguration("source_forward_axis")
    source_left_axis = LaunchConfiguration("source_left_axis")
    source_up_axis = LaunchConfiguration("source_up_axis")
    source_forward_sign = LaunchConfiguration("source_forward_sign")
    source_left_sign = LaunchConfiguration("source_left_sign")
    source_up_sign = LaunchConfiguration("source_up_sign")

    candidate_file = "loop_edges_bevplace_A_all.txt"
    verified_file = "loop_edges_bevplace_A_all_verified.txt"
    rejected_file = "loop_edges_bevplace_A_all_rejected.txt"
    debug_file = "loop_edges_bevplace_A_all_debug.txt"

    generate_candidates = ExecuteProcess(
        cmd=[
            bevplace_python,
            bevplace_script,
            "--session-dir", session_dir,
            "--variant", "A_all",
            "--checkpoint", checkpoint,
            "--source-forward-axis", source_forward_axis,
            "--source-left-axis", source_left_axis,
            "--source-up-axis", source_up_axis,
            "--source-forward-sign", source_forward_sign,
            "--source-left-sign", source_left_sign,
            "--source-up-sign", source_up_sign,
        ],
        output="screen",
    )
    verify = Node(
        package="fastlio_loop_backend",
        executable="loop_geometric_verifier_node",
        name="loop_geometric_verifier_node",
        output="screen",
        parameters=[
            config,
            {
                "session_dir": session_dir,
                "poses_file": "poses_raw.txt",
                "loop_candidates_file": candidate_file,
                "verified_output_file": verified_file,
                "rejected_output_file": rejected_file,
                "debug_output_file": debug_file,
            },
        ],
    )
    optimize = Node(
        package="fastlio_loop_backend",
        executable="pose_graph_optimizer_offline_node",
        name="pose_graph_optimizer_offline_node",
        output="screen",
        parameters=[
            optimizer_config,
            {
                "session_dir": session_dir,
                "poses_file": "poses_raw.txt",
                "loop_edges_file": verified_file,
                "output_poses_file": "poses_optimized.txt",
                "used_loop_edges_file": "loop_edges_bevplace_A_all_used.txt",
                "pruned_loop_edges_file": "loop_edges_bevplace_A_all_pruned.txt",
                "residuals_file": "loop_edges_bevplace_A_all_residuals.txt",
            },
        ],
        condition=IfCondition(run_optimizer),
    )

    def start_verification(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg="BEVPlace 候选生成失败，停止后续 small_gicp 和位姿图优化。")]
        return [LogInfo(msg="BEVPlace A_all 候选生成完成，开始 small_gicp 几何验证。"), verify]

    def start_optimization(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg="small_gicp 几何验证失败，停止位姿图优化。")]
        return [LogInfo(msg="small_gicp 几何验证完成。"), optimize]

    return LaunchDescription([
        DeclareLaunchArgument(
            "session_dir", default_value="mapping_sessions", description="要处理的 FAST-LIO 历史 session。"
        ),
        DeclareLaunchArgument(
            "bevplace_python",
            default_value=os.path.join(os.getcwd(), ".venv", "bevplace", "bin", "python"),
            description="已安装 CUDA PyTorch 的 BEVPlace++ Python；默认使用当前工作区 .venv/bevplace。",
        ),
        DeclareLaunchArgument(
            "checkpoint", default_value="CNN_weight/model_best.pth.tar", description="BEVPlace++ 模型权重。"
        ),
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "loop_geometric_verifier.yaml"),
            description="small_gicp 几何验证参数。",
        ),
        DeclareLaunchArgument(
            "optimizer_config",
            default_value=os.path.join(
                backend_share, "config", "pose_graph_optimizer_offline.yaml"
            ),
            description="离线位姿图优化参数。长路线可用 pose_graph_optimizer_offline_long_route.yaml "
                        "(放宽 raw consistency 平移门限)。",
        ),
        DeclareLaunchArgument(
            "run_optimizer", default_value="true", description="验证完成后运行离线位姿图优化。"
        ),
        # 地图坐标约定（建 BEV 库时用）。默认是 RSAIRY 历史地图（z 前 / x 左 / y 上）；
        # Livox MID-360S 建的新图传 x/y/z 且符号全 +1。
        DeclareLaunchArgument("source_forward_axis", default_value="z"),
        DeclareLaunchArgument("source_left_axis", default_value="x"),
        DeclareLaunchArgument("source_up_axis", default_value="y"),
        DeclareLaunchArgument("source_forward_sign", default_value="-1.0"),
        DeclareLaunchArgument("source_left_sign", default_value="-1.0"),
        DeclareLaunchArgument("source_up_sign", default_value="1.0"),
        generate_candidates,
        RegisterEventHandler(
            OnProcessExit(
                target_action=generate_candidates,
                on_exit=start_verification,
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=verify,
                on_exit=start_optimization,
            )
        ),
    ])
