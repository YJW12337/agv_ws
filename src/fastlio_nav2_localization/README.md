# fastlio_nav2_localization

这个包负责把 RSAIRY 原生点云直连 FAST-LIO、重定位、`map -> odom` TF、轮速或 FAST-LIO odom、Nav2 静态地图和局部体素避障串成一条导航链路。

导航与建图统一使用 `rslidar_sdk -> /rslidar_points + /rslidar_imu_data -> FAST-LIO RSAIRY handler`。
不再经过 `rsairy_to_livox_bridge`，因此不再使用 `/livox/lidar`、`/livox/imu` 或 Livox CustomMsg 重打包。

典型分工：

- `/map`：由 Nav2 `map_server` 发布静态占据栅格。
- `map -> odom`：由重定位节点发布，默认是 `teaser_feature_relocalization_node`。
- `odom -> base_link` 或 `odom -> base_footprint`：由 FAST-LIO odom bridge 或轮速 odom 发布。
- 当前定位点云：可用 FAST-LIO 去畸变后的 `/cloud_registered_imu`，也可用原始雷达 `/rslidar_points`。
- 局部避障点云：只使用完成去畸变和 ROS 轴转换的 `/cloud_registered_imu`。

不要同时启动多个 `map -> odom` 发布者，例如 AMCL、TEASER、PCD 重定位、BEVPlace verifier 同时发布 TF 会互相打架。

## 目录输入

多数 launch 通过 `session_dir:=...` 读取离线建图结果，常用文件如下：

- `poses_optimized.txt`：优化后的关键帧位姿。
- `keyframes/*.pcd`：关键帧点云。
- `red_yellow_removed_map.pcd`：清理后的全局 PCD 地图。
- `raycast_occupancy_grid.yaml`：Nav2 静态栅格地图（raycast 占用栅格图）。

## 节点清单

### C++ 节点

| 节点 | 作用 | 主要输入 | 主要输出 |
| --- | --- | --- | --- |
| `fastlio_odom_to_base_node` | 把 FAST-LIO odom 转成 Nav2 可用 odom/TF，并可重发布 body 点云 | `/Odometry`、`/cloud_registered_body` | `/fastlio_nav2/odom`、`odom -> base_link`、`/cloud_registered_imu` |
| `local_obstacle_cloud_filter_node` | 按地面高度、距离裁剪去畸变点云，并分别体素化障碍标记云和清障射线云 | `/cloud_registered_imu`、TF | `/fastlio_nav2/local_obstacles`、`/fastlio_nav2/local_clearing` |
| `teaser_feature_relocalization_node` | 主用重定位节点；Scan Context 找候选，TEASER/ICP 配准，发布 `map -> odom` | `/cloud_registered_imu` 或 `/rslidar_points`、`/initialpose`、可选 `/odom` 运动门控 | `map -> odom`、`/fastlio_nav2/teaser/status`、局部/目标/对齐点云 |
| `pcd_relocalization_node` | 旧版 PCD 重定位节点，支持 small_gicp/NDT | 当前点云 | `map -> odom`、状态和调试点云 |
| `initial_submap_localization_node` | 使用 `pcd_relocalization_node.cpp` 编译出的初始子图定位版本 | 当前点云 | 初始定位结果和调试点云 |
| `bevplace_registration_verifier_node` | BEVPlace 候选位姿的几何验证节点 | BEVPlace candidate、source cloud | verifier 状态、全局地图、调试点云；默认不发布 `map -> odom` |
| `raycast_occupancy_grid_node` | 离线按 poses 顺序重放 keyframes，局部估计 ground/obstacle/ignore，再用 ray casting、TEMP/STATIC 状态机和 log-odds 阈值生成 2D 栅格地图 | `poses_optimized.txt`、`keyframes/*.pcd` | `/raycast_occupancy_grid`、`raycast_occupancy_grid.pgm/.yaml`、CSV 调试表 |

### Python 和工具脚本

| 脚本 | 作用 |
| --- | --- |
| `bevplace_relocalization_node.py` | BEVPlace 描述子检索，发布候选位姿和 source cloud；默认不直接发布已验证 TF |
| `bevplace_extract_descriptors.py` | 离线提取 BEVPlace 描述子 |
| `bevplace_prepare_dataset.py` | 准备 BEVPlace 数据集 |
| `bevplace_retrieval_eval.py` | BEVPlace 检索评估 |
| `rviz2_gl3plus_wrapper.sh` | RViz OpenGL 兼容备用启动脚本；默认 launch 直接使用系统 `rviz2` |

## Launch 启动情况

| Launch | 启动内容 | 适用场景 |
| --- | --- | --- |
| `nav2_teaser_bringup_launch.py` | robot TF、RSAIRY 直连 FAST-LIO、odom bridge、局部障碍过滤、TEASER、VoxelLayer、RPP、RViz | FAST-LIO odom 主导航链路 |
| `nav2_bevplace_bringup_launch.py` | 复用主链路的局部避障，再启动 BEVPlace A_all、全局 verifier 和局部跟踪 | BEVPlace/人工初值导航 |
| `nav2_teaser_wheel_odom_bringup_launch.py` | 在主链路外加 `base_footprint -> base_link`；Nav2 使用 `/odom`；FAST-LIO 提供去畸变点云和局部避障 | 轮速 odom 导航 |
| `nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py` | `rslidar_sdk_node`、轮速 odom、原始 `/rslidar_points`、TEASER、Nav2；不启动 FAST-LIO，默认关闭局部体素避障 | 原始点云定位兼容链路 |
| `fastlio_teaser_localization_launch.py` | robot TF、RSAIRY 直连 FAST-LIO、odom bridge、TEASER、RViz | 不启动 Nav2，只看重定位 |
| `fastlio_teaser_localization_jetson_launch.py` | Jetson 轻量参数包装；额外启动 `map_server` 便于 RViz 看地图 | Jetson 实车调试 |
| `relocalization_bringup_launch.py` | robot TF、RSAIRY 直连 FAST-LIO、odom bridge、`pcd_relocalization_node`、RViz | 旧版 PCD 重定位全链路 |
| `fastlio_odom_bridge_launch.py` | 只启动 `fastlio_odom_to_base_node` | 单独调 odom/点云桥 |
| `teaser_feature_relocalization_launch.py` | 只启动 TEASER 重定位节点和 RViz | 上游点云/TF 已经存在时单独调重定位 |
| `pcd_relocalization_launch.py` | 只启动 `pcd_relocalization_node` | 单独调旧版 PCD 重定位 |
| `initial_submap_localization_launch.py` | 只启动 `initial_submap_localization_node` | 单独调初始子图定位 |
| `bevplace_relocalization_launch.py` | BEVPlace 检索节点、可选 verifier、RViz | BEVPlace 候选检索/几何验证 |
| `axis_remap_diagnostics_launch.py` | robot TF、FAST-LIO、两个不发布 TF 的 odom bridge 实例、RViz | 对比点云轴向重映射 |
| `raycast_occupancy_grid_launch.py` | 只启动离线 ray casting 栅格构建节点 | 从历史 session 生成 Nav2 可读 PGM/YAML 栅格 |

## 推荐启动

先构建并加载工作空间：

```bash
colcon build --packages-select fastlio_nav2_localization --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export SESSION=/home/yu/cleaner/mapping_sessions/你的_session   # 建图 session (含 poses_optimized.txt + keyframes/)
```

### 准备 BEV 数据集（BEVPlace 定位前先跑一次）

从建图 session 的 `poses_optimized.txt` + `keyframes/*.pcd` 生成 BEV 图片数据集（`A_all` / `B_no_ceiling` / `C_no_ground_no_ceiling` 三个 variant）：

```bash
python3 src/fastlio_nav2_localization/scripts/bevplace_prepare_dataset.py \
  --session-dir $SESSION \
  --output-dir $SESSION/bevplace_prepared_accum2 \
  --accumulate-neighbor-keyframes 2
```

生成 `$SESSION/bevplace_prepared_accum2/A_all/` 等目录，供 BEVPlace 检索使用。

BEVPlace++ A_all 自动定位 + Nav2（推荐）：

```bash
ros2 launch fastlio_nav2_localization nav2_bevplace_bringup_launch.py \
  session_dir:=$SESSION
```

如需关闭 BEVPlace 专用 RViz，可追加 `bevplace_rviz:=false`；内层基础 bringup 的 `rviz:=false` 只用于避免重复启动 RViz。

启动后会在收到足够点云时立即使用最新帧做 BEVPlace 检索和全局 small_gicp 验证。验证通过后将结果作为定位种子交给 `LOCAL_TRACKING`，后者每 `4 s` 使用 `last_map_T_odom × current_odom_T_lidar` 计算先验，在 `poses_optimized.txt` 中查找附近关键帧并用 GICP 校正 `map->odom`。RViz `/initialpose` 也直接进入同一套局部跟踪。BEVPlace 失败时不会重复计算同一位置，只有 odom 平移达到 `0.50 m` 或转角达到 `10°` 才使用最新点云重试。运行前 session 需要包含 `bevplace_prepared_accum2/A_all/`、`poses_optimized.txt`、`keyframes/`、`red_yellow_removed_map.pcd` 和 `raycast_occupancy_grid.yaml`。

定位状态：

```bash
ros2 topic echo /fastlio_nav2/bevplace/status
ros2 topic echo /fastlio_nav2/bevplace/verifier/status
ros2 topic echo /fastlio_nav2/bevplace/local_tracking/status
```

FAST-LIO 点云/odom + TEASER + Nav2：

```bash
ros2 launch fastlio_nav2_localization nav2_teaser_bringup_launch.py session_dir:=$SESSION
```

主链路默认启用局部避障：

```text
/cloud_registered_imu
  -> local_obstacle_cloud_filter_node
  -> /fastlio_nav2/local_obstacles（只标记 0.05 m 体素）
  -> /fastlio_nav2/local_clearing（0.10 m 体素，只做清障射线）
  -> VoxelLayer -> InflationLayer -> Local Costmap
  -> Regulated Pure Pursuit -> cmd_vel
```

普通 FAST-LIO odom 模式以 `base_link` 为高度零点，默认保留 `-0.14～0.56 m`；
轮速模式以 `base_footprint` 为高度零点，默认保留离地 `0.05～0.75 m`。
障碍标记距离为 `0.10～3.00 m`，清障射线保留到 `3.50 m`。导航专用
`rsairy_navigation_local_avoidance.yaml` 把 FAST-LIO `blind` 从建图默认的
`1.0 m` 降到与 RSAIRY 驱动一致的 `0.10 m`，不修改建图配置。对应的
`rslidar_rsairy_fastlio_navigation_local_avoidance.yaml` 也只由导航主链路和
轮速导航链路使用；原始点云兼容链路仍保持原驱动近距配置。

RPP 会按曲率和膨胀代价值减速，并检查当前速度指令对应的圆弧碰撞；它在路径被完全堵住时会停车等待/触发恢复，不主动搜索左右绕行轨迹。

每次导航会自动写入 `$SESSION/导航log/<启动时间>/log/`。其中的
`fastlio_runtime_log.csv` 可分析 odom、LiDAR/IMU 时序、有效点和 FAST-LIO 配准质量；
可通过 `enable_fastlio_runtime_logger:=false` 关闭，或用 `navigation_log_name:=...` 指定目录名。

轮速 odom + FAST-LIO 点云 + TEASER + Nav2：

```bash
ros2 topic echo /odom --once
ros2 launch fastlio_nav2_localization nav2_teaser_wheel_odom_bringup_launch.py session_dir:=$SESSION
```

轮速 odom + 原始雷达点云 + TEASER + Nav2：

```bash
ros2 topic echo /odom --once
ros2 launch fastlio_nav2_localization nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py session_dir:=$SESSION
```

只看 FAST-LIO + TEASER 重定位，不启动 Nav2：

```bash
ros2 launch fastlio_nav2_localization fastlio_teaser_localization_launch.py session_dir:=$SESSION
```

从历史 keyframes 生成 ray casting 占据栅格：

```bash
ros2 launch fastlio_nav2_localization raycast_occupancy_grid_launch.py session_dir:=$SESSION
```

## 示教复现与停靠点

teach-and-repeat 三个节点：

| 节点 | 作用 | 说明 |
| --- | --- | --- |
| `path_recorder` | 录路线 | 遥控走一圈, 采样 TF 位姿存 YAML（`recorded_path_*.yaml`） |
| `path_follower` | 跟踪回放 | 沿 `/teach_path` 走（RPP/Stanley/纯跟踪），点云急停 |
| `waypoint_docking` | 停靠点编排 | 复用 `path_follower`，依次去点 + 停靠计时 |

### 1. 录一条完整路线

```bash
ros2 launch fastlio_nav2_localization path_recorder_launch.py
# 遥控走一圈 (检测到 /cmd_vel 自动开始); 走完手动结束并保存:
ros2 service call /path_recorder/finish std_srvs/srv/Trigger
```

### 2. 路径复现（回放单条路线）

```bash
ros2 launch fastlio_nav2_localization path_replay_launch.py \
  path_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml
```

启动后 `path_loader` 加载 YAML → 发布到 `/teach_path` → 自动调 `/path_follower/start_follow` 开始跟踪。也可手动控制：

```bash
ros2 service call /path_follower/start_follow std_srvs/srv/Trigger   # 开始/重新开始跟踪
ros2 service call /path_follower/pause std_srvs/srv/Trigger          # 暂停
ros2 service call /path_follower/resume std_srvs/srv/Trigger         # 恢复
ros2 service call /path_follower/stop std_srvs/srv/Trigger           # 停止
```

### 3. 一键录制：完整路线 + 沿途停靠点

```bash
ros2 launch fastlio_nav2_localization teach_record_launch.py
# 遥控走完整圈 (自动开始录路线), 途中每个停靠位置停一下:
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger
# 走完手动结束路线:
ros2 service call /path_recorder/finish std_srvs/srv/Trigger
# 停靠点保存:
ros2 service call /waypoint_docking/save std_srvs/srv/Trigger
```

### 4. 停靠点回放（沿路线依次停靠）

停靠点沿真实路线走（复现弯道/绕障），而不是两点直线：

```bash
ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
  route_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
  points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml
ros2 service call /waypoint_docking/start std_srvs/srv/Trigger
```

`route_file` 为空时退化为两点直线导航。停靠点 YAML 里会记录 `route_file`，下次 `~/load` 自动带路线。

### 服务指令速查

`waypoint_docking`（`/waypoint_docking/*`）：

| 服务 | 类型 | 说明 |
| --- | --- | --- |
| `~/start` | Trigger | 按列表顺序依次停靠（全部点） |
| `~/start_selected` | `StartSelected` | 选择指定序号停靠，1-based（`{indices: [2, 5]}`） |
| `~/stop` | Trigger | 停止整个流程 |
| `~/skip` | Trigger | 跳过当前停靠（提前去下一点） |
| `~/pause` / `~/resume` | Trigger | 暂停 / 恢复 |
| `~/add_current` | Trigger | 记录当前位姿为停靠点 |
| `~/save` / `~/load` | Trigger | 保存 / 加载停靠点 YAML |
| `~/list` / `~/clear` / `~/remove_last` | Trigger | 查看 / 清空 / 删最后一个 |

```bash
ros2 service call /waypoint_docking/start std_srvs/srv/Trigger
ros2 service call /waypoint_docking/skip std_srvs/srv/Trigger
ros2 service call /waypoint_docking/start_selected \
  fastlio_nav2_localization/srv/StartSelected "{indices: [2, 5]}"
```

`path_recorder`（`/path_recorder/*`）：`~/start` / `~/pause` / `~/finish` / `~/clear` / `~/get_path`。
`path_follower`（`/path_follower/*`）：`~/start_follow` / `~/stop` / `~/pause` / `~/resume`。

## TF 和话题约定

FAST-LIO 默认链路：

```text
map --teaser_feature_relocalization_node--> odom --fastlio_odom_to_base_node--> base_link
```

轮速 odom 链路：

```text
map --teaser_feature_relocalization_node--> odom --轮速odom节点--> base_footprint --static_tf--> base_link
```

原始雷达点云链路还需要 `base_link -> rslidar` 静态 TF。对应 launch 已经提供默认静态 TF 参数，实车外参变化时要同步修改。

## 常用检查

```bash
ros2 topic echo /fastlio_nav2/teaser/status
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic hz /cloud_registered_imu
ros2 topic hz /fastlio_nav2/local_obstacles
ros2 topic hz /fastlio_nav2/local_clearing
ros2 topic echo /local_costmap/published_footprint --once
ros2 topic hz /rslidar_points
ros2 lifecycle get /map_server
```

常见现象：

- `waiting_for_local_submap frames=0`：当前点云没有进重定位节点，先查点云 topic 和 TF。
- `map -> odom` 不动：先确认 TEASER 状态、候选数、配准是否成功。
- 轮速模式下 Nav2 抖动：先查 `/odom`、`odom -> base_footprint`、`map -> odom` 的频率和跳变。
- 原始雷达模式下静止才重定位：检查 `teaser_feature_relocalization_raw_rslidar.yaml` 的运动门控参数。
