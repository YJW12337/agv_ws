# ============================================================================
# 洗地机器人 — 完整启动文档
# ============================================================================
#
# 两个工作空间:
#   ~/cleaner/       ← TEASER 定位 + Nav2 导航 (本仓库)
#   ~/scrubber_ws/   ← 覆盖清扫管线 + AMCL 旧方案
#
# 建图 session 数据: ~/cleaner/mapping_sessions/
#
# 整体流程:
#   离线预处理 (一次) → 在线启动 (TEASER+Nav2) → 录边界 → 规划覆盖路径 → 跟随执行
# ============================================================================


# ============================================================================
# 0. 准备工作 (所有模式共用)
# ============================================================================

# ----- 打开 CAN -----
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
ip -d link show can0

# ----- 底盘驱动 (轮速 odom + 电机控制) -----
# 启动后发布 /odom + odom→base_footprint TF, 订阅 /cmd_vel 驱动电机
ros2 run turn_on_robot turn_on_robot

# ----- 键盘遥控 (备用, 手动绕边界/回充电桩) -----
ros2 run keyboard_control keyboard_control
# 按键: i=前进  ,=后退  j=左转  l=右转  u/o=斜行  space=急停
#       q/z=加减速  w/x=调线速度  e/c=调角速度  b=切模式


# ============================================================================
# 1. 离线预处理 (build_map 产物的后处理)
# ============================================================================
#
# 对 FAST-LIO 在线建图 session 做 7 步后处理, 生成 TEASER 定位 + Nav2 导航所需文件.
# 每个 session 只需要跑一次.

source ~/cleaner/install/setup.bash
cd ~/cleaner

# ----- 完整 7 步流水线 -----
./src/fastlio_loop_backend/scripts/run_preprocessing.sh mapping_sessions/<session_name>

# ----- 跳过回环检测 (已有 loop_edges_verified.txt) -----
./src/fastlio_loop_backend/scripts/run_preprocessing.sh mapping_sessions/<session_name> --skip-loop

# ----- 跳过回环 + 跳过重建 (已有所有产物, 只补缺) -----
./src/fastlio_loop_backend/scripts/run_preprocessing.sh mapping_sessions/<session_name> --skip-loop --skip-rebuild

# 7 步流水线:
#   Step 1: map_rebuilder        → raw_map.pcd              (合并所有关键帧)
#   Step 2: scan_context         → loop_edges_sc.txt        (ScanContext 回环候选)
#   Step 3: loop_geometric_verifier → loop_edges_verified.txt (GICP 几何验证)
#   Step 4: pose_graph_optimizer → poses_optimized.txt      (GTSAM 位姿图优化)
#   Step 5: corrected_map_builder → corrected_map.pcd       (用优化后位姿重建地图)
#   Step 6: dynamic_map_cleaner  → red_yellow_removed_map.pcd (射线追踪剔除动态点)
#   Step 7: elevation_map_builder → elevation_nav2_static_map.yaml+pgm (Nav2 栅格图)

# 最终产物 (TEASER 定位 + Nav2 导航需要):
#   red_yellow_removed_map.pcd        ← TEASER 全局点云地图 (18m 半径裁出 target submap)
#   poses_optimized.txt               ← TEASER 关键帧位姿数据库 (local tracking 查最近帧)
#   elevation_nav2_static_map.yaml    ← Nav2 静态栅格地图 (global_costmap 订阅)
#   elevation_nav2_static_map.pgm

# 每一步独立运行, 已存在的产物默认跳过 (幂等).


# ============================================================================
# 2. 在线启动: TEASER 定位 + Nav2 导航
# ============================================================================
#
# 核心架构:
#   robot_state_publisher → RSAIRY+FAST-LIO → odom_bridge → TEASER → Nav2
#
# TF 链:
#   map →(TEASER, 4s校准/20Hz广播)→ odom →(fastlio_odom_bridge, 100Hz)→ base_link
#                                                                          → imu_link (URDF)
#                                                                          → lidar_link (URDF)
#
# 话题:
#   /fastlio_nav2/odom       ← Nav2 controller/planner 订阅 (100Hz)
#   /cloud_registered_imu    ← TEASER 订阅, 去畸变点云 (10Hz)
#   /scan                    ← pointcloud_to_laserscan 输出 (10Hz, 可选)
#   /fastlio_nav2/teaser/status ← 定位状态 (String)

source ~/cleaner/install/setup.bash

# ----------------------------------------------------------------------------
# 模式A: 完整模式 (定位 + Nav2 导航 + 动态避障)  [推荐]
# ----------------------------------------------------------------------------
# 启动所有模块, 包含 pointcloud_to_laserscan 做动态障碍物检测.
ros2 launch fastlio_nav2_localization cleaner_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name>

# ----------------------------------------------------------------------------
# 模式B: 只调试定位 (不启动 Nav2)
# ----------------------------------------------------------------------------
# TEASER 定位跑起来后, 在 RViz 看 local_submap / target_submap / aligned_submap 匹配效果.
ros2 launch fastlio_nav2_localization cleaner_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name> \
  start_nav2:=false

# 也可以直接用不带 Nav2 的纯定位 launch:
ros2 launch fastlio_nav2_localization fastlio_teaser_localization_launch.py \
  session_dir:=mapping_sessions/<session_name>

# ----------------------------------------------------------------------------
# 模式C: 纯静态地图导航 (不启动动态避障)
# ----------------------------------------------------------------------------
# 只依赖 elevation_nav2_static_map, 不使用 /scan + obstacle_layer.
# 适用于无明显动态障碍物的场景.
ros2 launch fastlio_nav2_localization cleaner_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name> \
  start_obstacle_avoidance:=false

# ----------------------------------------------------------------------------
# 模式D: Jetson 无 RViz 模式
# ----------------------------------------------------------------------------
# 不启动 RViz, 减少 GPU 负载.
ros2 launch fastlio_nav2_localization cleaner_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name> \
  rviz:=false

# Jetson 还可以用专门调过的 teaser 参数 (降低 CPU 负载):
ros2 launch fastlio_nav2_localization fastlio_teaser_localization_jetson_launch.py \
  session_dir:=mapping_sessions/<session_name>

# ----------------------------------------------------------------------------
# 模式E: 轮速 odom 模式 (turn_on_robot 提供 /odom)
# ----------------------------------------------------------------------------
# 使用 turn_on_robot 的轮速里程计, FAST-LIO 只提供点云 (不做 odom).
# Nav2 读取 /odom, 基准帧使用 base_footprint.
ros2 launch fastlio_nav2_localization nav2_teaser_wheel_odom_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name>

# 如果连 FAST-LIO 都不启动 (raw rslidar 点云直连 TEASER):
ros2 launch fastlio_nav2_localization nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name>

# ----------------------------------------------------------------------------
# 启动后操作:
#   1. RViz 点击 "2D Pose Estimate" 给初始位姿 (/initialpose)
#      → TEASER 用此初值切到 LocalTracking, 后续靠 FAST-LIO odom 持续跟踪
#   2. ros2 topic echo /fastlio_nav2/teaser/status
#      → 看到 "local_tracking_accepted" 即定位成功
#   3. RViz 点击 "Nav2 Goal" 发目标点
#      → 或: ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: ...}"
# ----------------------------------------------------------------------------


# ============================================================================
# 3. 覆盖清扫管线 (scrubber_ws)
# ============================================================================
#
# 3 步: 录边界 → 生成覆盖路径 → 纯跟踪执行
# 以下命令需要 TEASER 定位已跑通 (map 帧存在).

source ~/scrubber_ws/install/setup.bash

# ----- 3.1 录制边界 (area_recorder) -----
ros2 launch cover area_recorder_launch.py \
  output_dir:=~/cleaner/mapping_sessions \
  global_frame:=map              # 必须是 map (TEASER 发布 map→odom 后 map 帧才存在)

# 服务控制:
ros2 service call /area_recorder/start       std_srvs/srv/Trigger "{}"   # 开始录制
# ... 遥控/推 Nav2 Goal 绕区域边界一圈 ...
ros2 service call /area_recorder/finish      std_srvs/srv/Trigger "{}"   # 结束录制
# → 保存到 ~/cleaner/mapping_sessions/<session_name>/area_polygon.yaml

ros2 service call /area_recorder/pause       std_srvs/srv/Trigger "{}"   # 暂停
ros2 service call /area_recorder/clear       std_srvs/srv/Trigger "{}"   # 清除重录
ros2 service call /area_recorder/get_polygon std_srvs/srv/Trigger "{}"   # 查看当前多边形

# ----- 3.2 生成覆盖路径 (coverage_planner) -----
# 从 area_recorder 输出加载多边形 (推荐):
ros2 launch cover coverage_planner_launch.py \
  polygon_yaml:=~/cleaner/mapping_sessions/<session_name>/area_polygon.yaml \
  frame_id:=map

# 可选参数:
#   swath_angle:=0.0        扫线角度(度), 负值=自动最优
#   coverage_width:=0.55    覆盖宽度(m), 默认 0.55
#   turn_type:=dubins       转弯类型: dubins / reeds_shepp
#   headland_swaths:=0      边界绕圈数, 默认 0 (不绕)

# → 发布 /coverage_path (nav_msgs/Path, transient_local QoS)

# ----- 3.3 路径跟踪 (pure_pursuit_follower) -----
ros2 launch cover pure_pursuit_follower_launch.py

# 服务控制:
ros2 service call /pure_pursuit_follower/start_follow std_srvs/srv/Trigger "{}"   # 开始跟踪
ros2 service call /pure_pursuit_follower/pause        std_srvs/srv/Trigger "{}"   # 暂停
ros2 service call /pure_pursuit_follower/resume       std_srvs/srv/Trigger "{}"   # 恢复
ros2 service call /pure_pursuit_follower/stop         std_srvs/srv/Trigger "{}"   # 停止

# → 发布 /cmd_vel → 底盘, 障碍自动急停, 到达终点自动停止
# → 纯跟踪前视距离 = lookahead_base + lookahead_kv × 当前速度 (自适应)
# → 订阅 /rslidar_points 做前方障碍物检测 (避障由 follower 自己处理)


# ============================================================================
# 4. 验证命令
# ============================================================================

source ~/cleaner/install/setup.bash

# TF 树 (验证完整定位链)
ros2 run tf2_ros tf2_echo map odom              # TEASER 发布的 map→odom (每 4s 校准)
ros2 run tf2_ros tf2_echo odom base_link        # FAST-LIO odom→base_link (100Hz)
ros2 run tf2_tools view_frames                  # 生成 frames.pdf 可视化整个 TF 树

# 话题
ros2 topic hz /fastlio_nav2/odom                # odom 话题频率 (Nav2 控制器用)
ros2 topic hz /cloud_registered_imu             # 去畸变点云 (TEASER 用)
ros2 topic hz /scan                             # LaserScan (避障用, 需 start_obstacle_avoidance=true)
ros2 topic hz /map                              # 静态栅格地图
ros2 topic echo /fastlio_nav2/teaser/status     # 定位状态文本
ros2 topic echo /cmd_vel                        # Nav2 速度指令输出

# Lifecycle
ros2 lifecycle get /map_server                  # 应该是 active (state=3)

# 全部 node 列表
ros2 node list
ros2 node info /teaser_feature_relocalization_node


# ============================================================================
# 5. 关键参数速查
# ============================================================================

# ---- TEASER 定位 ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/teaser_feature_relocalization.yaml
#   relocalization_period_sec: 4.0         定位触发周期 (秒)
#   local_submap_duration_sec: 3.0         局部子图累积时长
#   local_submap_radius_m: 18.0            局部子图半径
#   local_tracking_failure_threshold: 3    局部跟踪连续失败 → 全局恢复
#   manual_local_tracking_failure_threshold: 12  手动初值模式下的连续失败阈值
#   max_sc_distance: 0.55                  ScanContext 候选距离上限
#   top_k_candidates: 20                   ScanContext 召回候选数
#   teaser_noise_bound_m: 0.45            TEASER++ 噪声界
#   max_fitness_score: 0.30               GICP fitness 上限
#   max_mean_error_m: 0.35                GICP 平均误差上限
#   max_rmse_m: 0.50                      GICP RMSE 上限
#   min_overlap_ratio: 0.40               GICP 重合率下限
#   max_map_odom_jump_m: 0.6              稳态跳变检测 (米)
#   recovery_max_map_odom_jump_m: 1.5     恢复模式跳变容忍 (米)
#   require_initial_confirmation: true    初始定位需连续多帧确认
#   initial_confirmation_count: 3         需要连续 3 帧确认

# Jetson 调优配置 (更低线程/点数): teaser_feature_relocalization_jetson.yaml
# Raw rslidar 配置 (无 FAST-LIO 预处理): teaser_feature_relocalization_raw_rslidar.yaml

# ---- Nav2 导航 ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/nav2_cleaner_params.yaml
#   controller_server:
#     max_vel_x: 0.15           最大线速度 (m/s)
#     max_speed_xy: 0.25        速度上界
#     max_vel_theta: 0.8        最大角速度 (rad/s)
#     acc_lim_x: 1.0            线加速度 (m/s²)
#     acc_lim_theta: 1.6        角加速度 (rad/s²)
#     vx_samples: 20            速度采样数
#     sim_time: 1.7             前向预测时长 (s)
#     xy_goal_tolerance: 0.25   到达精度 (m)
#     yaw_goal_tolerance: 0.25  朝向精度 (rad)
#   local_costmap:
#     width/height: 5           局部窗口 5m×5m
#     resolution: 0.05          分辨率 5cm
#     robot_radius: 0.35        机器人半径 35cm
#     obstacle_layer:
#       topic: /scan              障碍物数据源
#       max_obstacle_height: 0.35 障碍高度上限 (与 laserscan 对齐)
#       min_obstacle_height: 0.05 障碍高度下限 (过滤地面)
#       obstacle_max_range: 12.0  障碍标记距离
#       clearing: true            障碍消失后清除
#       marking: true             新障碍出现时标记
#     inflation_radius: 0.55    膨胀半径 55cm

# 轮速 odom 用: nav2_teaser_wheel_odom_params.yaml (odom_topic=/odom, base_frame=base_footprint)

# ---- 点云转 LaserScan ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/pointcloud_to_laserscan.yaml
#   target_frame: base_link         输出坐标系
#   min_height: 0.05 / max_height: 0.35  高度截取 (仅机器人碰撞高度)
#   angle_increment: 0.0174533      ≈1° 分辨率 (360 个射线)
#   range_min: 0.3 / max: 15.0      有效测距范围

# ---- 底盘 (turn_on_robot) ----
# 源码: ~/cleaner/src/turn_on_robot/src/serial_connect.cpp
#   Wheel_distance  = 0.544m        轮间距
#   Wheel_Diameter  = 0.21m         轮径
#   Motor_Gear_Ratio = 20           减速比
#   Motor_Pole_Pair  = 5            极对数
#   GAIN = 1000                     占空比增益

# ---- 覆盖清扫 ----
# area_recorder:
#   output_dir         输出根目录
#   global_frame       参考帧 (TEASER=map)
#   session_name       会话名 (空=自动匹配最新)
#   min_point_distance 采样间距 (m), 默认 0.1
#
# coverage_planner:
#   polygon_yaml       边界文件 (area_recorder 输出)
#   frame_id           发布坐标系 (map)
#   coverage_width     覆盖宽度 (m), 默认 0.55
#   swath_angle        扫线角度 (度), 负值=自动最优
#   turn_type          转弯类型: dubins / reeds_shepp
#
# pure_pursuit_follower:
#   lookahead_base     基础前视距离 (m)
#   lookahead_kv       速度比例系数 (前视距离随速度增大)
#   max_speed          最大线速度 (m/s), 默认 0.5
#   max_angular_speed  最大角速度 (rad/s), 默认 1.0
#   obstacle_stop_dist 障碍检测停止距离 (m)


# ============================================================================
# 补充: AMCL 定位链路 (scrubber_ws 旧方案, 不用 FAST-LIO odom)
# ============================================================================
#
# 此链路使用:
#   - turn_on_robot 轮速 odom (/odom, odom→base_footprint)
#   - rslidar_sdk 原生点云 → pointcloud_to_laserscan → /scan
#   - AMCL 粒子滤波定位 (2D, 2000 粒子)
#   - Nav2 导航
#
# 与 TEASER 方案的区别:
#   - AMCL 是 2D 概率定位 (x, y, yaw), TEASER 是 3D 优化定位 (6DoF)
#   - AMCL 需要 /scan (LaserScan), TEASER 需要点云 (PointCloud2)
#   - AMCL 轻量但无法处理坡度/6DoF 位姿, TEASER 重但精确

source ~/scrubber_ws/install/setup.bash

# 终端1: 雷达桥接 + FAST-LIO (提供点云, 不用其 odom)
ros2 launch rsairy_to_livox_bridge rsairy_fastlio_bridge_launch.py rviz:=false

# 终端2: 点云 → LaserScan (/rslidar_points → /scan)
ros2 launch rsairy_to_livox_bridge pointcloud_to_laserscan_launch.py

# 终端3: Nav2 完整导航 (AMCL + 地图服务 + 导航栈 + RViz)
ros2 launch cover navigation_launch.py \
  map_yaml:=~/cleaner/mapping_sessions/<session_name>/elevation_nav2_static_map.yaml

# 一键启动 (覆盖 odometry + 传感器 + Nav2):
ros2 launch cover bringup_all_launch.py \
  map_yaml:=~/cleaner/mapping_sessions/<session_name>/elevation_nav2_static_map.yaml


# ============================================================================
# 可用 launch 文件索引
# ============================================================================
#
# ~/cleaner/src/fastlio_nav2_localization/launch/
#   cleaner_bringup_launch.py                        ← 主入口 (TEASER+Nav2+避障)
#   nav2_teaser_bringup_launch.py                    ← TEASER+Nav2 (无避障, 原版)
#   nav2_teaser_wheel_odom_bringup_launch.py           ← 轮速 odom + FAST-LIO 点云
#   nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py ← raw rslidar + 轮速 odom
#   fastlio_teaser_localization_launch.py              ← 纯定位 (无 Nav2)
#   fastlio_teaser_localization_jetson_launch.py       ← Jetson 调优纯定位
#   pcd_relocalization_launch.py                       ← PCD GICP/NDT 定位 (备选)
#   teaser_feature_relocalization_launch.py            ← TEASER 定位单节点
#   fastlio_odom_bridge_launch.py                      ← odom 桥接单节点
#
# ~/cleaner/src/fastlio_loop_backend/launch/
#   rsairy_fastlio_loop_launch.py                    ← 在线建图+回环
#   map_rebuilder_launch.py                          ← Step 1: 重建原始地图
#   corrected_map_builder_launch.py                  ← Step 5: 校正后地图
#   dynamic_map_cleaner_launch.py                    ← Step 6: 动态点清理
#   elevation_map_builder_launch.py                  ← Step 7: 高程+Nav2栅格
#   loop_geometric_verifier_launch.py                ← Step 3: GICP 几何验证
#   pose_graph_optimizer_offline_launch.py           ← Step 4: GTSAM 位姿优化
#   offline_keyframe_replayer_launch.py              ← 离线轨迹回放+RViz
#
# ~/scrubber_ws/src/cover/launch/
#   area_recorder_launch.py                          ← 边界录制
#   coverage_planner_launch.py                       ← 覆盖路径生成
#   pure_pursuit_follower_launch.py                  ← 纯跟踪执行
#   navigation_launch.py                             ← AMCL+Nav2 导航
#   bringup_all_launch.py                            ← odom+传感器+Nav2 一键启动
#   odometry_launch.py                               ← robot_state_publisher + turn_on_robot
#   sensors_launch.py                                ← LiDAR + pointcloud_to_laserscan

SESSION=mapping_sessions/2026-07-18_14-39-09

# DWB（局部重规划绕行，现在默认）
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
session_dir:=$SESSION

# RPP（纯追踪+碰撞停车，旧版本）
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  params_file:=/home/yu/cleaner/install/fastlio_nav2_localization/share/fastlio_nav2_localization/config/nav2_smac_lattice_diff_params.yaml

