# fastlio_robot_description

这个包提供 RSAIRY 小车的 URDF/Xacro 模型和 `robot_state_publisher` 启动文件，主要用于 Nav2 / RViz 可视化。

## 默认模型

坐标约定：

```text
+X: 车头
+Y: 左侧
+Z: 上方
```

默认尺寸：

```text
小车整体可视化外形: 长 0.74m，宽 0.40m，高 0.48m
base_link: 底盘/车体中心，离地约 0.19m
imu_link:  x=0.37m，y=0.0m，z=0.29m，相对 base_link
lidar_link: 与 imu_link 同原点，IMU 视为雷达内置
```

因此在默认参数下，IMU/LiDAR 原点的近似离地高度是：

```text
0.19m + 0.29m = 0.48m
```

默认姿态：

```text
base_link: 水平
imu_link: 参考实测 FAST-LIO body 姿态，rpy=(-0.337, -0.305, -0.318) deg
lidar_link: 默认与 imu_link 同姿态，避免对已经转成 ROS 轴的点云再次旋转
```

注意：这个包只发布 `base_link -> imu_link -> lidar_link` 静态结构 TF，不发布里程计，也不默认发布 `base_footprint -> base_link`。这里的 `base_link` 是底盘/车体中心，不是离地投影点。这样后续 FAST-LIO 或定位节点发布 `odom -> base_link` 时，不会出现 `base_link` 同时拥有两个父节点。

运行导航时仍需要 FAST-LIO 或定位节点发布：

```text
odom -> base_link
```

或者根据你的实际链路发布：

```text
map -> odom -> base_link
```

## 编译

```bash
cd /home/lwm/clean_fastlio2
colcon build --packages-select fastlio_robot_description
source install/setup.bash
```

## 启动

只发布模型 TF：

```bash
ros2 launch fastlio_robot_description robot_state_publisher_launch.py
```

同时打开 RViz：

```bash
ros2 launch fastlio_robot_description robot_state_publisher_launch.py rviz:=true
```

查看静态 TF：

```bash
ros2 topic echo /tf_static --once
```

如果后续确实需要 `base_footprint`，建议让动态里程计发布：

```text
odom -> base_footprint -> base_link
```

此时不要再让其他节点同时发布 `odom -> base_link`。

## 常用覆盖参数

```bash
ros2 launch fastlio_robot_description robot_state_publisher_launch.py \
  sensor_x:=0.37 \
  sensor_z:=0.29 \
  vehicle_length:=0.74 \
  vehicle_width:=0.40 \
  vehicle_height:=0.48 \
  base_link_height_above_ground:=0.19
```

如果后续实际标定出更准确的安装姿态，可以覆盖：

```bash
ros2 launch fastlio_robot_description robot_state_publisher_launch.py \
  imu_roll:=0.0 imu_pitch:=0.0 imu_yaw:=0.0 \
  lidar_roll:=0.0 lidar_pitch:=0.0 lidar_yaw:=0.0
```

注意：`fastlio_rsairy_livox.yaml` 里的 LiDAR-in-IMU 外参属于 FAST-LIO 前端内部使用的原始坐标关系。当前 Nav2/RViz 链路里的 `/cloud_registered_imu` 已经由桥接节点转成 `imu_link` 的 ROS 轴，因此默认不再把那组大旋转发布成 `imu_link -> lidar_link`。
