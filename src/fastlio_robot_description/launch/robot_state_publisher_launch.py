import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share_dir = get_package_share_directory("fastlio_robot_description")
    default_model = os.path.join(share_dir, "urdf", "rsairy_nav2_robot.urdf.xacro")
    default_rviz = os.path.join(share_dir, "rviz", "robot_description.rviz")

    model = LaunchConfiguration("model")
    prefix = LaunchConfiguration("prefix")
    vehicle_length = LaunchConfiguration("vehicle_length")
    vehicle_width = LaunchConfiguration("vehicle_width")
    vehicle_height = LaunchConfiguration("vehicle_height")
    base_link_height_above_ground = LaunchConfiguration("base_link_height_above_ground")
    sensor_x = LaunchConfiguration("sensor_x")
    sensor_y = LaunchConfiguration("sensor_y")
    sensor_z = LaunchConfiguration("sensor_z")
    imu_roll = LaunchConfiguration("imu_roll")
    imu_pitch = LaunchConfiguration("imu_pitch")
    imu_yaw = LaunchConfiguration("imu_yaw")
    lidar_roll = LaunchConfiguration("lidar_roll")
    lidar_pitch = LaunchConfiguration("lidar_pitch")
    lidar_yaw = LaunchConfiguration("lidar_yaw")
    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_frequency = LaunchConfiguration("publish_frequency")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    output = LaunchConfiguration("output")

    robot_description = ParameterValue(
        Command([
            "xacro ", model,
            " prefix:=", prefix,
            " vehicle_length:=", vehicle_length,
            " vehicle_width:=", vehicle_width,
            " vehicle_height:=", vehicle_height,
            " base_link_height_above_ground:=", base_link_height_above_ground,
            " sensor_x:=", sensor_x,
            " sensor_y:=", sensor_y,
            " sensor_z:=", sensor_z,
            " imu_roll:=", imu_roll,
            " imu_pitch:=", imu_pitch,
            " imu_yaw:=", imu_yaw,
            " lidar_roll:=", lidar_roll,
            " lidar_pitch:=", lidar_pitch,
            " lidar_yaw:=", lidar_yaw,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=default_model),
        DeclareLaunchArgument("prefix", default_value=""),
        DeclareLaunchArgument("vehicle_length", default_value="0.74"),
        DeclareLaunchArgument("vehicle_width", default_value="0.40"),
        DeclareLaunchArgument("vehicle_height", default_value="0.48"),
        DeclareLaunchArgument("base_link_height_above_ground", default_value="0.19"),
        DeclareLaunchArgument("sensor_x", default_value="0.37"),
        DeclareLaunchArgument("sensor_y", default_value="0.0"),
        DeclareLaunchArgument("sensor_z", default_value="0.29"),
        DeclareLaunchArgument("imu_roll", default_value="-0.0058817596"),
        DeclareLaunchArgument("imu_pitch", default_value="-0.0053232542"),
        DeclareLaunchArgument("imu_yaw", default_value="-0.0055501470"),
        DeclareLaunchArgument("lidar_roll", default_value="0.0"),
        DeclareLaunchArgument("lidar_pitch", default_value="0.0"),
        DeclareLaunchArgument("lidar_yaw", default_value="0.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_frequency", default_value="20.0"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("rviz_config", default_value=default_rviz),
        DeclareLaunchArgument(
            "output",
            default_value="screen",
            description="节点输出位置。screen 用于调试，log 可让总 bringup 终端更干净。",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output=output,
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": use_sim_time,
                "publish_frequency": publish_frequency,
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output=output,
            condition=IfCondition(rviz),
        ),
    ])
