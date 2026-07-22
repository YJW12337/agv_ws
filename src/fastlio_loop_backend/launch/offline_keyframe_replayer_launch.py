import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    backend_share = get_package_share_directory("fastlio_loop_backend")

    config = LaunchConfiguration("config")
    session_dir = LaunchConfiguration("session_dir")
    poses_file = LaunchConfiguration("poses_file")
    replay_rate_hz = LaunchConfiguration("replay_rate_hz")
    use_recorded_timing = LaunchConfiguration("use_recorded_timing")
    repeat = LaunchConfiguration("repeat")
    start_keyframe_id = LaunchConfiguration("start_keyframe_id")
    end_keyframe_id = LaunchConfiguration("end_keyframe_id")
    publish_accumulated_cloud = LaunchConfiguration("publish_accumulated_cloud")
    keyframe_topic = LaunchConfiguration("keyframe_topic")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=os.path.join(backend_share, "config", "offline_keyframe_replayer.yaml"),
            description="Offline keyframe replayer parameter file.",
        ),
        DeclareLaunchArgument(
            "session_dir",
            default_value="mapping_sessions",
            description="Mapping session directory containing poses and keyframes/.",
        ),
        DeclareLaunchArgument(
            "poses_file",
            default_value="poses_optimized.txt",
            description="Optimized pose file to replay.",
        ),
        DeclareLaunchArgument(
            "replay_rate_hz",
            default_value="2.0",
            description="Fixed replay rate. Ignored when use_recorded_timing is true.",
        ),
        DeclareLaunchArgument(
            "use_recorded_timing",
            default_value="false",
            description="Replay according to timestamp deltas in poses_file.",
        ),
        DeclareLaunchArgument(
            "repeat",
            default_value="false",
            description="Restart replay when the last keyframe is reached.",
        ),
        DeclareLaunchArgument(
            "start_keyframe_id",
            default_value="-1",
            description="First keyframe id to replay. -1 starts from the first pose row.",
        ),
        DeclareLaunchArgument(
            "end_keyframe_id",
            default_value="-1",
            description="Last keyframe id to replay. -1 replays to the end.",
        ),
        DeclareLaunchArgument(
            "publish_accumulated_cloud",
            default_value="true",
            description="Publish an accumulated map preview for RViz.",
        ),
        DeclareLaunchArgument(
            "keyframe_topic",
            default_value="/fastlio_loop/replay/keyframe",
            description="Republished optimized Keyframe topic.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Start RViz with accumulated cloud and replay path displays.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(backend_share, "config", "offline_keyframe_replayer.rviz"),
            description="RViz config for offline keyframe replay.",
        ),
        Node(
            package="fastlio_loop_backend",
            executable="offline_keyframe_replayer_node",
            name="offline_keyframe_replayer_node",
            output="screen",
            parameters=[
                config,
                {
                    "session_dir": session_dir,
                    "poses_file": poses_file,
                    "replay_rate_hz": ParameterValue(replay_rate_hz, value_type=float),
                    "use_recorded_timing": ParameterValue(use_recorded_timing, value_type=bool),
                    "repeat": ParameterValue(repeat, value_type=bool),
                    "start_keyframe_id": ParameterValue(start_keyframe_id, value_type=int),
                    "end_keyframe_id": ParameterValue(end_keyframe_id, value_type=int),
                    "publish_accumulated_cloud": ParameterValue(publish_accumulated_cloud, value_type=bool),
                    "keyframe_topic": keyframe_topic,
                },
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="offline_keyframe_replay_rviz",
            output="screen",
            arguments=["-d", rviz_config],
            additional_env={
                "__NV_PRIME_RENDER_OFFLOAD": "1",
                "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
                "__VK_LAYER_NV_optimus": "NVIDIA_only",
                "LIBGL_ALWAYS_SOFTWARE": "0",
            },
            condition=IfCondition(rviz),
        ),
    ])
