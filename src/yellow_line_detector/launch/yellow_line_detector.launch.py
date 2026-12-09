from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('color_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('roi_top_ratio', default_value='0.45'),
        DeclareLaunchArgument('min_area', default_value='300'),
        DeclareLaunchArgument('process_scale', default_value='1.0'),
        DeclareLaunchArgument('publish_debug', default_value='true'),
        DeclareLaunchArgument('namespace', default_value=''),
    ]
    node = Node(
        package='yellow_line_detector',
        executable='yellow_line_detector_node',
        name='yellow_line_detector',
        namespace=LaunchConfiguration('namespace'),
        parameters=[{
            'color_topic': LaunchConfiguration('color_topic'),
            'roi_top_ratio': LaunchConfiguration('roi_top_ratio'),
            'min_area': LaunchConfiguration('min_area'),
            'process_scale': LaunchConfiguration('process_scale'),
            'publish_debug': LaunchConfiguration('publish_debug'),
        }],
        output='screen',
    )
    return LaunchDescription(args + [node])
