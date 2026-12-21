import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Livox MID-360S · 车体顶部中间安装版（版本 B）。

    只改 URDF 的静态 TF 输入，不复制 URDF：
      base_link -> imu_link : x=0, y=+0.005m（左偏 0.5cm）, z=+0.30m, rpy=0
      imu_link  -> lidar_link : 恒等（Livox 的 IMU 在雷达内部，两者共点共向）

    旧 RSAIRY 版本仍是 robot_state_publisher_launch.py 的默认值
    （sensor_x=0.37, sensor_z=0.29, imu_* 有轻微安装偏角），两者互不影响。
    启动时用 robot_launch 参数选版本。
    """
    share_dir = get_package_share_directory("fastlio_robot_description")
    base_launch = os.path.join(share_dir, "launch", "robot_state_publisher_launch.py")

    return LaunchDescription([
        # 显式转发原有参数，方便 bringup 统一覆盖；默认值保持与旧版一致。
        DeclareLaunchArgument("prefix", default_value=""),
        DeclareLaunchArgument("vehicle_length", default_value="0.74"),
        DeclareLaunchArgument("vehicle_width", default_value="0.40"),
        DeclareLaunchArgument("vehicle_height", default_value="0.48"),
        DeclareLaunchArgument("base_link_height_above_ground", default_value="0.19"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_frequency", default_value="20.0"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=os.path.join(share_dir, "rviz", "robot_description.rviz"),
        ),
        DeclareLaunchArgument("output", default_value="screen"),
        # 版本 B 的安装量：车体顶部中间、x 前 y 左 z 上、无旋转。
        DeclareLaunchArgument("sensor_x", default_value="0.0"),
        DeclareLaunchArgument("sensor_y", default_value="0.005"),
        DeclareLaunchArgument("sensor_z", default_value="0.30"),
        DeclareLaunchArgument("imu_roll", default_value="0.0"),
        DeclareLaunchArgument("imu_pitch", default_value="0.0"),
        DeclareLaunchArgument("imu_yaw", default_value="0.0"),
        DeclareLaunchArgument("lidar_roll", default_value="0.0"),
        DeclareLaunchArgument("lidar_pitch", default_value="0.0"),
        DeclareLaunchArgument("lidar_yaw", default_value="0.0"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch),
            launch_arguments={
                "prefix": LaunchConfiguration("prefix"),
                "vehicle_length": LaunchConfiguration("vehicle_length"),
                "vehicle_width": LaunchConfiguration("vehicle_width"),
                "vehicle_height": LaunchConfiguration("vehicle_height"),
                "base_link_height_above_ground": LaunchConfiguration(
                    "base_link_height_above_ground"
                ),
                "sensor_x": LaunchConfiguration("sensor_x"),
                "sensor_y": LaunchConfiguration("sensor_y"),
                "sensor_z": LaunchConfiguration("sensor_z"),
                "imu_roll": LaunchConfiguration("imu_roll"),
                "imu_pitch": LaunchConfiguration("imu_pitch"),
                "imu_yaw": LaunchConfiguration("imu_yaw"),
                "lidar_roll": LaunchConfiguration("lidar_roll"),
                "lidar_pitch": LaunchConfiguration("lidar_pitch"),
                "lidar_yaw": LaunchConfiguration("lidar_yaw"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "publish_frequency": LaunchConfiguration("publish_frequency"),
                "rviz": LaunchConfiguration("rviz"),
                "rviz_config": LaunchConfiguration("rviz_config"),
                "output": LaunchConfiguration("output"),
            }.items(),
        ),
    ])
