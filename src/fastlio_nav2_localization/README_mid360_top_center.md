# 外参两个版本：RSAIRY（旧） / Livox MID-360S 顶部中间（新）

> 完整的两套传感器启动顺序（建图 + 离线 8 步）见仓库根目录 `readme.txt` 第 **1.5 节**。

两版外参完全并存，旧文件一个都没改，靠启动参数选版本。

## 版本 A：RSAIRY（默认，保持原样）

| 内容 | 文件 |
|---|---|
| URDF 静态 TF（base_link→imu_link→lidar_link） | `fastlio_robot_description/launch/robot_state_publisher_launch.py` |
| 桥接轴向/偏移 | `fastlio_nav2_localization/config/fastlio_odom_bridge.yaml` |
| FAST-LIO | `FAST_LIO_ROS2/config/rsairy.yaml`、`rslidar_rsairy_fastlio*.yaml` |
| 建图启动 | `FAST_LIO_ROS2/launch/rsairy_mapping.launch.py` |
| 外参值 | x=0.37, y=0, z=0.29；轴向 z 前 / x 左 / y 上（带 −1） |

## 版本 B：Livox MID-360S，车体顶部中间

| 内容 | 文件 |
|---|---|
| URDF 静态 TF | `fastlio_robot_description/launch/mid360_robot_state_publisher_launch.py` |
| 桥接轴向/偏移 | `fastlio_nav2_localization/config/fastlio_odom_bridge_mid360.yaml` |
| FAST-LIO | `FAST_LIO_ROS2/config/mid360_top_center.yaml` |
| 建图启动（含驱动） | `FAST_LIO_ROS2/launch/mid360_mapping.launch.py` |
| 外参值 | x=0, y=+0.005（左偏 0.5cm）, z=+0.30；轴向 x 前 / y 左 / z 上（恒等） |

FAST-LIO 的 `extrinsic_T/R` 是雷达内部 IMU↔光学中心（Livox 官方值），
和安装位置无关；安装位置只在上面的 TF 和桥接里。

## 启动

建图（Livox 驱动 + FAST-LIO + 关键帧 + 运行日志）：

```bash
ros2 launch fast_lio mid360_mapping.launch.py
```

单独起 TF 和桥接：

```bash
ros2 launch fastlio_robot_description mid360_robot_state_publisher_launch.py
ros2 launch fastlio_nav2_localization fastlio_odom_bridge_launch.py \
  config:=$HOME/cleaner/install/fastlio_nav2_localization/share/fastlio_nav2_localization/config/fastlio_odom_bridge_mid360.yaml
```

导航总 launch（其余参数不变，只换这三个）：

```bash
ros2 launch fastlio_nav2_localization nav2_bevplace_bringup_launch.py \
  robot_launch:=$HOME/cleaner/install/fastlio_robot_description/share/fastlio_robot_description/launch/mid360_robot_state_publisher_launch.py \
  odom_bridge_config:=$HOME/cleaner/install/fastlio_nav2_localization/share/fastlio_nav2_localization/config/fastlio_odom_bridge_mid360.yaml \
  fastlio_launch:=$HOME/cleaner/install/fast_lio/share/fast_lio/launch/mid360_mapping.launch.py \
  fastlio_config:=$HOME/cleaner/install/fast_lio/share/fast_lio/config/mid360_top_center.yaml
```

## 车体自身结构掩膜

雷达正后方有一块随车固定的安装座/线缆接头，在雷达系里每帧固定出现：
方位 **150°~220°**、仰角 **-5°~+12°**、距离 **0.11~0.27 m**（约 130 点/帧）。

两个 Livox 配置的 `preprocess.self_mask_*` 已按实测值剔除（方位 145°~225°、
仰角 -12°~+18°、距离 <0.35 m），只删这一小块，不影响其它方向的近距点。
实测（blind=0.1 时对比）：该扇区点数 39/帧 → 0/帧，总点数不变。

定位链路的原始点云（`/cloud_registered_imu_raw` 的 Livox 版）也必须用同一组参数
做剔除，否则 BEVPlace 会把这块结构当近距障碍。

## 自检

```bash
ros2 run tf2_ros tf2_echo base_link imu_link
# 期望 Translation: [0.000, 0.005, 0.300]，RPY 全 0

ros2 run tf2_ros tf2_echo odom base_link
# 期望静止时 z≈−0.30、RPY≈0（0.5cm 左偏体现为 y≈−0.005）
```

旧地图（RSAIRY 建图）的 `teaser_feature_relocalization.yaml` /
`bevplace_relocalization.yaml` 里 `source_*_axis` 仍是 z/x/y 那一套，
因为那是**地图**的坐标约定；等用 Livox 重建地图后再改成恒等。
