from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('input_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('output_topic', default_value='/cmd_vel_avoid'),
        DeclareLaunchArgument('line_metrics_topic',
                              default_value='/yellow_line_detector/metrics'),
        DeclareLaunchArgument('k_offset', default_value='0.60'),
        DeclareLaunchArgument('max_bias_angular', default_value='0.25'),
        DeclareLaunchArgument('offset_deadband', default_value='0.05'),
        DeclareLaunchArgument('bias_tau_sec', default_value='0.20'),
        DeclareLaunchArgument('max_output_angular', default_value='0.45'),
        DeclareLaunchArgument('invert_steer', default_value='false'),
        DeclareLaunchArgument('linear_slowdown_gain', default_value='0.0'),
        DeclareLaunchArgument('allow_in_place_avoidance', default_value='false'),
    ]
    node = Node(
        package='yellow_line_detector',
        executable='yellow_line_avoid_node',
        name='yellow_line_avoid',
        parameters=[{
            'input_topic': LaunchConfiguration('input_topic'),
            'output_topic': LaunchConfiguration('output_topic'),
            'line_metrics_topic': LaunchConfiguration('line_metrics_topic'),
            'k_offset': LaunchConfiguration('k_offset'),
            'max_bias_angular': LaunchConfiguration('max_bias_angular'),
            'offset_deadband': LaunchConfiguration('offset_deadband'),
            'bias_tau_sec': LaunchConfiguration('bias_tau_sec'),
            'max_output_angular': LaunchConfiguration('max_output_angular'),
            'invert_steer': LaunchConfiguration('invert_steer'),
            'linear_slowdown_gain': LaunchConfiguration('linear_slowdown_gain'),
            'allow_in_place_avoidance': LaunchConfiguration('allow_in_place_avoidance'),
        }],
        output='screen',
    )
    return LaunchDescription(args + [node])
