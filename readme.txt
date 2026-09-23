# ============================================================================
# 洗地机器人 — 完整启动文档
# ============================================================================
#
# 两个工作空间:
#   ~/cleaner/       ← TEASER/BEVPlace 定位 + Nav2 导航 (本仓库)
#   ~/scrubber_ws/   ← 覆盖清扫管线 + AMCL 旧方案
#
# 建图 session 数据: ~/cleaner/mapping_sessions/
#
# 整体流程:
#   离线建图 (在线SLAM+后处理) → 在线导航 (BEVPlace+TEASER+Nav2) → 覆盖清扫
# ============================================================================


# ============================================================================
# 0. 准备工作 (所有模式共用)
# ============================================================================

# ----- 打开 CAN -----
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up

# ----- 底盘驱动 (轮速 odom + 电机控制) -----
# 启动后发布 /odom + odom→base_footprint TF, 订阅 /cmd_vel 驱动电机
ros2 run turn_on_robot turn_on_robot --ros-args -p publish_tf:=false


# ----- 键盘遥控 (备用, 手动绕边界/回充电桩) -----
ros2 run keyboard_control keyboard_control
# 按键: i=前进  ,=后退  j=左转  l=右转  u/o=斜行  space=急停
#       q/z=加减速  w/x=调线速度  e/c=调角速度  b=切模式


# ============================================================================
# 1. 离线预处理: 在线 SLAM → 后处理 → 导航可用地图
# ============================================================================
#
# 整个流程分两大阶段:
#   A. 在线 SLAM 采集 (在机器人上遥控走一遍)
#   B. 离线后处理 (在工作站上跑, 也可以机器人上跑)
#
# 最终产物:
#   poses_optimized.txt                ← TEASER 关键帧位姿数据库
#   red_yellow_removed_map.pcd         ← TEASER 全局点云地图
#   elevation_nav2_static_map.yaml     ← Nav2 静态栅格地图
#   elevation_nav2_static_map.pgm
#   bevplace_prepared_accum2/A_all/    ← BEVPlace++ 描述子数据库

source ~/cleaner/install/setup.bash
cd ~/cleaner

# ----------------------------------------------------------------------------
# A. 在线 SLAM 采集 (在机器人上)
# ----------------------------------------------------------------------------
# 启动 FAST-LIO 直连建图 + 关键帧保存, 手动遥控走遍所有区域.
# 用直连 launch (rsairy_mapping); 不要用 rsairy_fastlio_loop_launch ——
#   后者走 rsairy_to_livox_bridge, 桥接 point_filter_num=2 × FAST-LIO=10
#   把点云砍到 1/20, 退化走廊里旋转不可观测, 建图漂移 ~7m。
ros2 launch fast_lio rsairy_mapping.launch.py \
  output_dir:=mapping_sessions/2026-XX-XX_XX-XX-XX

# 建图操作要点 (把漂移压到回环后端能闭合的 2m 以内):
#   1. 全程速度 ≤ 0.1 m/s (别急, 参考 07-18 好图是 0.07 m/s)
#   2. 拐角/坡道处原地转 90°, 有条件时车头横向扫一段
#   3. 走闭合回环; 中途每走一小圈就回到起点闭合一次, 别一条直线往返
#   4. 坡道上下各慢扫一遍 (z 上下 7~9m 的坡道是主要漂移源)

# 走完后 Ctrl+C. 产出:
#   keyframes/000000.pcd ... 000NNN.pcd   (关键帧)
#   poses_raw.txt                          (原始位姿)

# ----------------------------------------------------------------------------
# B. 离线后处理 (8 步, 在工作站上跑)
# ----------------------------------------------------------------------------
SESSION=mapping_sessions/2026-XX-XX_XX-XX-XX

# Step 1: 用原始位姿拼接全局点云
ros2 launch fastlio_loop_backend map_rebuilder_launch.py \
  session_dir:=$SESSION \
  poses_file:=poses_raw.txt \
  output_pcd:=raw_map.pcd

# Step 2: BEVPlace++ 描述子数据库 (全局定位必需)
# 需要 CUDA PyTorch, 在工作站 GPU 上跑.
python3 src/fastlio_nav2_localization/scripts/bevplace_prepare_dataset.py \
  --session-dir $SESSION \
  --output-dir $SESSION/bevplace_prepared_accum2 \
  --accumulate-neighbor-keyframes 2
# 产出: bevplace_prepared_accum2/A_all/

# Step 3: BEVPlace++ 回环检测 + GICP 几何验证 + GTSAM 位姿图优化 (一键)
ros2 launch fastlio_loop_backend bevplace_offline_loop_launch.py \
  session_dir:=$SESSION \
  run_optimizer:=true
# 产出: poses_optimized.txt + loop_edges_bevplace_A_all_*.txt

# Step 4: 用优化后位姿重建地图
ros2 launch fastlio_loop_backend corrected_map_builder_launch.py \
  session_dir:=$SESSION
# 产出: corrected_map.pcd

# Step 5: 动态物体去除 (射线追踪剔除行人/移动物体)
ros2 launch fastlio_loop_backend dynamic_map_cleaner_launch.py \
  session_dir:=$SESSION \
  poses_file:=poses_optimized.txt \
  input_pcd:=corrected_map.pcd
# 产出: red_yellow_removed_map.pcd + voxel_probability_map.pcd + dynamic_voxels.csv

# Step 6: 高程分析 + Nav2 静态栅格地图
ros2 launch fastlio_loop_backend elevation_map_builder_launch.py \
  session_dir:=$SESSION \
  input_pcd:=red_yellow_removed_map.pcd
# 产出: elevation_nav2_static_map.yaml + elevation_nav2_static_map.pgm

# Step 7 (可选): Raycast 占据栅格 (备用 2D 地图)
ros2 launch fastlio_nav2_localization raycast_occupancy_grid_launch.py \
  session_dir:=$SESSION
# 产出: raycast_occupancy_grid.yaml + raycast_occupancy_grid.pgm

# 完成! 现在可以跑导航了.


# ============================================================================
# 2. 在线导航: BEVPlace + TEASER 定位 + Nav2
# ============================================================================
#
# 定位架构 (2026.08 更新):
#
#   BEVPlace++ (ResNet34+NetVLAD, CUDA)
#     → 全局初始化 (启动时跑一次, 成功后休眠)
#     → 唤醒条件: TEASER 局部跟踪连续失败
#     → 输出: 全局定位种子 → verifier (multi-yaw GICP) → TEASER
#
#   TEASER (局部跟踪 only, enable_initial_global_search=false)
#     → 接收 BEVPlace 种子 或 /initialpose 手动初值
#     → 每 4s 跑一次 small_gicp 局部跟踪
#     → 连续 3 次失败 → 通知 BEVPlace 唤醒做全局重定位
#     → 发布 map→odom TF (20Hz 广播, 每 4s GICP 更新)
#
#   FAST-LIO (仅去畸变, 里程计已由轮速接管)
#     → 输入: raw LiDAR + IMU
#     → 输出: /cloud_registered_body (去畸变点云)
#     → odom bridge 仅做坐标转换, 不订阅 FAST-LIO odom
#
#   轮速里程计 (serial_connect / turn_on_robot)
#     → 发布 /odom + TF odom→base_footprint
#     → Nav2 和 TEASER 都从 odom→base_footprint 拿局部运动
#
# TF 链:
#   map →(TEASER GICP, 4s 校准 / 20Hz 广播)→ odom
#        →(serial_connect 轮速, 高频)→ base_footprint
#        →(URDF static)→ base_link →(URDF static)→ imu_link
#
# 话题:
#   /odom                        ← serial_connect 轮速里程计
#   /cloud_registered_imu        ← FAST-LIO 去畸变 → bridge 坐标转换
#   /fastlio_nav2/bevplace/status          ← BEVPlace 状态
#   /fastlio_nav2/bevplace/local_tracking/status  ← TEASER 局部跟踪状态

source ~/cleaner/install/setup.bash

# ----------------------------------------------------------------------------
# 模式A: BEVPlace + TEASER + 轮速 odom (默认, 推荐)
# ----------------------------------------------------------------------------
# BEVPlace 做全局初始化, TEASER 做局部跟踪, 轮速做 odom→base.
# FAST-LIO 仅去畸变, 里程计由轮速接管.
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=mapping_sessions/<session_name>

# 切回 FAST-LIO odom (如果轮速有问题):
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=mapping_sessions/<session_name> \
  odom_bridge_enable_odom_input:=true \
  odom_bridge_publish_tf:=true \
  odom_bridge_publish_odom:=true \
  base_frame:=base_link \
  params_file:=<install>/config/nav2_smac_lattice_diff_params.yaml

# ----------------------------------------------------------------------------
# 模式B: 纯 TEASER 定位 (不用 BEVPlace, 手动给初值)
# ----------------------------------------------------------------------------
# TEASER 全模式: ScanContext + TEASER++ + GICP.
# 不需要 CUDA/BEVPlace, 适合 Jetson 或纯 CPU 环境.
ros2 launch fastlio_nav2_localization nav2_teaser_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name>

# 纯定位 (不启动 Nav2, 调试用):
ros2 launch fastlio_nav2_localization fastlio_teaser_localization_launch.py \
  session_dir:=mapping_sessions/<session_name>

# Jetson 调优版 (降低线程/点数):
ros2 launch fastlio_nav2_localization fastlio_teaser_localization_jetson_launch.py \
  session_dir:=mapping_sessions/<session_name>

# ----------------------------------------------------------------------------
# 模式C: 只调试定位 (不启动 Nav2)
# ----------------------------------------------------------------------------
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=mapping_sessions/<session_name> \
  start_nav2:=false

# ----------------------------------------------------------------------------
# 模式D: Jetson / 无 GPU 模式
# ----------------------------------------------------------------------------
# 不启动 RViz + 不启动 BEVPlace (用纯 TEASER 定位):
ros2 launch fastlio_nav2_localization nav2_teaser_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name> \
  rviz:=false

# Jetson 调优版:
ros2 launch fastlio_nav2_localization fastlio_teaser_localization_jetson_launch.py \
  session_dir:=mapping_sessions/<session_name>

# ----------------------------------------------------------------------------
# 模式E: 轮速 odom + 纯 TEASER (不用 FAST-LIO odom)
# ----------------------------------------------------------------------------
ros2 launch fastlio_nav2_localization nav2_teaser_wheel_odom_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name>

# 如果连 FAST-LIO 都不启动 (raw rslidar 点云直连 TEASER):
ros2 launch fastlio_nav2_localization nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name>

# ----------------------------------------------------------------------------
# 启动后操作:
#   BEVPlace 模式:
#     1. 等待 ~10 秒, BEVPlace 自动搜索全局位置
#     2. ros2 topic echo /fastlio_nav2/bevplace/local_tracking/status
#        → 看到 "local_tracking_accepted" 即定位成功
#     3. RViz 点击 "Nav2 Goal" 发目标点
#
#   纯 TEASER 模式:
#     1. RViz 点击 "2D Pose Estimate" 给初始位姿 (/initialpose)
#     2. ros2 topic echo /fastlio_nav2/teaser/status
#        → 看到 "local_tracking_accepted" 即定位成功
#     3. RViz 点击 "Nav2 Goal" 发目标点
# ----------------------------------------------------------------------------


# ============================================================================
# 3. 示教-重放: 自动录制路径 + 跟踪回放 (NEW 2026.08)
# ============================================================================
#
# 两步: 录制 (Teach) → 回放 (Repeat)
# 所有节点都在 cleaner 工作空间内, 完全自包含, 不依赖 scrubber_ws.
# 录制阶段自动检测 /cmd_vel 上的人工控制 (keyboard / joystick),
# 从 TF (map→base_footprint) 采样位姿保存为 YAML.
# 回放阶段用 path_follower (纯跟踪) 或 Nav2 navigate_through_poses 跟踪路径.

source ~/cleaner/install/setup.bash

# ----------------------------------------------------------------------------
# 3.1 录制路径 (path_recorder)
# ----------------------------------------------------------------------------
# 方式1: 自动模式 (默认), 监控 /cmd_vel, 检测到人为控制自动开始
ros2 launch fastlio_nav2_localization path_recorder_launch.py \
  output_dir:=/home/yu/cleaner/mapping_sessions \
  global_frame:=map


# 方式2: 纯手动模式, 通过服务控制
ros2 launch fastlio_nav2_localization path_recorder_launch.py auto_record:=false

# 录制过程:
#   - 启动 path_recorder
#   - 用键盘遥控机器人走一遍你想记录的路径
#   - 停止遥控后 3 秒自动保存 (或手动调 finish 服务)
#   → 保存到 mapping_sessions/<session_name>/recorded_path_<timestamp>.yaml

# 服务控制 (所有模式通用):
ros2 service call /path_recorder/start     std_srvs/srv/Trigger "{}"   # 手动开始
ros2 service call /path_recorder/pause     std_srvs/srv/Trigger "{}"   # 暂停/继续
ros2 service call /path_recorder/finish    std_srvs/srv/Trigger "{}"   # 结束保存
ros2 service call /path_recorder/clear     std_srvs/srv/Trigger "{}"   # 清除
ros2 service call /path_recorder/get_path  std_srvs/srv/Trigger "{}"   # 查看路径 JSON

# 可视化:
#   RViz → Add → By Topic → /path_recorder/track (录制中实时轨迹)
#   RViz → Add → By Topic → /path_recorder/saved_path (最终简化路径)

# ----------------------------------------------------------------------------
# 3.2 回放路径 (path_replay)
# ----------------------------------------------------------------------------
# 方式1: path_follower 回放 (简单, 推荐)
ros2 launch fastlio_nav2_localization path_replay_launch.py \
  path_file:=mapping_sessions/<session>/recorded_path_<timestamp>.yaml

# 方式2: Nav2 navigate_through_poses 回放 (完整导航栈, 代价地图避障)
ros2 launch fastlio_nav2_localization path_replay_launch.py \
  path_file:=mapping_sessions/<session>/recorded_path_<timestamp>.yaml \
  use_nav2:=true

# 回放过程:
#   - 自动加载 YAML → 发布 /teach_path → 自动调用 start_follow
#   - 机器人按录制路径行驶
#   - 障碍物检测自动急停 (path_follower 模式)
#   - 到达终点自动停止

# 手动回放 (先加载, 再手动启动跟踪):
ros2 run fastlio_nav2_localization path_loader.py \
  path_file:=mapping_sessions/<session>/recorded_path_<timestamp>.yaml \
  auto_start:=false
# ... 就绪后 ...
ros2 service call /path_follower/start_follow std_srvs/srv/Trigger "{}"

# ----------------------------------------------------------------------------
# 3.3 YAML 路径格式
# ----------------------------------------------------------------------------
# recorded_path_<ts>.yaml 格式:
#   /* path_recorder */:
#     ros__parameters:
#       global_frame: "map"
#       robot_frame: "base_footprint"
#       recorded_path:
#         - [x, y, yaw, timestamp_sec]  ← 每行一个位姿
#         - [1.234, 5.678, 0.523, 1755000000.123]
#         ...

# ----------------------------------------------------------------------------
# 3.4 多点临时停靠点 (waypoint_docking) (NEW 2026.08)
# ----------------------------------------------------------------------------
# 设置多个停靠点, 机器人依次前往并在每点停靠指定时长, 之后去下一点.
# 复用 path_follower 做点间跟踪 (不重复造轮子), 编排器只负责"去哪/停多久/何时去下一点".

# 启动 (编排器 + path_follower 一起拉起):
ros2 launch fastlio_nav2_localization waypoint_docking_launch.py

# 用预编辑好的 YAML 启动 (自动加载停靠点):
ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
  points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml

# 方式1: 遥控录点 (逐个开到位后记录当前位姿):
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger "{}"   # 记录当前位置为停靠点
# ... 遥控到下一个点, 再 add_current ...

# 方式2: 手动编辑 YAML (见 3.5 格式), 然后加载:
ros2 service call /waypoint_docking/load  std_srvs/srv/Trigger "{}"         # 从 points_file 加载

# 停靠点管理:
ros2 service call /waypoint_docking/list        std_srvs/srv/Trigger "{}"   # 查看 JSON
ros2 service call /waypoint_docking/save        std_srvs/srv/Trigger "{}"   # 保存到 YAML
ros2 service call /waypoint_docking/remove_last std_srvs/srv/Trigger "{}"   # 删除最后一个
ros2 service call /waypoint_docking/clear       std_srvs/srv/Trigger "{}"   # 清空

# 执行控制:
ros2 service call /waypoint_docking/start  std_srvs/srv/Trigger "{}"   # 开始依次停靠 (全部点)

# 只停靠指定几个点 (1-based 序号, 按给定顺序依次停靠):
ros2 service call /waypoint_docking/start_selected \
  fastlio_nav2_localization/srv/StartSelected "{indices: [2, 5, 7]}"

ros2 service call /waypoint_docking/skip   std_srvs/srv/Trigger "{}"   # 跳过当前停靠(提前离开)
ros2 service call /waypoint_docking/pause  std_srvs/srv/Trigger "{}"   # 暂停
ros2 service call /waypoint_docking/resume std_srvs/srv/Trigger "{}"   # 恢复
ros2 service call /waypoint_docking/stop   std_srvs/srv/Trigger "{}"   # 停止整个流程

# 可视化:
#   RViz → Add → By Topic → /waypoint_docking/dock_markers (停靠点+序号)
#   RViz → Add → By Topic → /waypoint_docking/status (状态文字)

# ----------------------------------------------------------------------------
# 3.5 停靠点 YAML 格式
# ----------------------------------------------------------------------------
# dock_points_<ts>.yaml 格式:
#   waypoint_docking:
#     ros__parameters:
#       global_frame: "map"
#       default_stay_sec: 5.0
#       dock_points:
#         - [x, y, yaw, stay_sec]   ← 每行一个停靠点 (stay_sec 可省略, 用默认)
#         - [1.0, 2.0, 0.0, 5.0]
#         - [3.5, 4.0, 1.57]

# ----------------------------------------------------------------------------
# 3.6 完整启动命令 (从零到执行)
# ----------------------------------------------------------------------------
# 前置: 底盘 + 定位必须先跑通 (map→base_footprint TF 存在), 编排器才能工作.

# 终端0 — CAN + 底盘驱动
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
ros2 run turn_on_robot turn_on_robot

# 终端1 — 定位 (二选一)
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=mapping_sessions/<session_name>
# 或 (纯 TEASER + 轮速, 无 GPU):
ros2 launch fastlio_nav2_localization nav2_teaser_wheel_odom_bringup_launch.py \
  session_dir:=mapping_sessions/<session_name>

# 终端2 — 停靠点编排器 (自动拉起 path_follower, auto_start 模式)
source ~/cleaner/install/setup.bash
ros2 launch fastlio_nav2_localization waypoint_docking_launch.py

# 终端3 — 键盘遥控 (录点时用)
ros2 run keyboard_control keyboard_control

# ---- 典型流程: 录 3 点 → 只停靠 1、3 点 ----
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger "{}"   # 点1
# ... 遥控到点2 ...
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger "{}"   # 点2
# ... 遥控到点3 ...
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger "{}"   # 点3

ros2 service call /waypoint_docking/list std_srvs/srv/Trigger "{}"          # 确认
ros2 service call /waypoint_docking/save std_srvs/srv/Trigger "{}"          # 保存 (可选)

ros2 service call /waypoint_docking/start std_srvs/srv/Trigger "{}"         # 全部停靠
# 或只停靠指定几个点:
ros2 service call /waypoint_docking/start_selected \
  fastlio_nav2_localization/srv/StartSelected "{indices: [1, 3]}"

# ============================================================================
# 4. 覆盖清扫管线 (scrubber_ws)
# ============================================================================
#
# 3 步: 录边界 → 生成覆盖路径 → 纯跟踪执行
# 以下命令需要定位已跑通 (map 帧存在).

source ~/scrubber_ws/install/setup.bash

# ----- 3.1 录制边界 (area_recorder) -----
ros2 launch cover area_recorder_launch.py \
  output_dir:=~/cleaner/mapping_sessions \
  global_frame:=map

# 服务控制:
ros2 service call /area_recorder/start       std_srvs/srv/Trigger "{}"   # 开始录制
# ... 遥控/推 Nav2 Goal 绕区域边界一圈 ...
ros2 service call /area_recorder/finish      std_srvs/srv/Trigger "{}"   # 结束录制
# → 保存到 mapping_sessions/<session_name>/area_polygon.yaml

ros2 service call /area_recorder/pause       std_srvs/srv/Trigger "{}"   # 暂停
ros2 service call /area_recorder/clear       std_srvs/srv/Trigger "{}"   # 清除重录
ros2 service call /area_recorder/get_polygon std_srvs/srv/Trigger "{}"   # 查看当前多边形

# ----- 3.2 生成覆盖路径 (coverage_planner) -----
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
ros2 service call /path_follower/start_follow std_srvs/srv/Trigger "{}"   # 开始跟踪
ros2 service call /path_follower/pause        std_srvs/srv/Trigger "{}"   # 暂停
ros2 service call /path_follower/resume       std_srvs/srv/Trigger "{}"   # 恢复
ros2 service call /path_follower/stop         std_srvs/srv/Trigger "{}"   # 停止

# → 发布 /cmd_vel → 底盘, 障碍自动急停, 到达终点自动停止


# ============================================================================
# 5. 验证命令
# ============================================================================

source ~/cleaner/install/setup.bash

# TF 树
ros2 run tf2_ros tf2_echo map odom              # TEASER 发布的 map→odom
ros2 run tf2_ros tf2_echo odom base_footprint   # 轮速 odom→base_footprint
ros2 run tf2_tools view_frames                  # 生成 frames.pdf 可视化 TF 树

# 话题
ros2 topic hz /odom                             # 轮速里程计
ros2 topic hz /cloud_registered_imu             # 去畸变点云 (TEASER 用)
ros2 topic hz /map                              # 静态栅格地图

# 定位状态 (二选一, 取决于用的模式)
ros2 topic echo /fastlio_nav2/bevplace/local_tracking/status   # BEVPlace 模式
ros2 topic echo /fastlio_nav2/teaser/status                    # 纯 TEASER 模式

# BEVPlace 状态
ros2 topic echo /fastlio_nav2/bevplace/status

# Nav2
ros2 topic echo /cmd_vel                        # Nav2 速度指令输出
ros2 lifecycle get /map_server                  # 应该是 active (state=3)

# 全部 node
ros2 node list
ros2 node info /teaser_feature_relocalization_node
ros2 node info /bevplace_relocalization_node


# ============================================================================
# 6. 关键参数速查
# ============================================================================

# ---- BEVPlace++ 全局定位 ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/bevplace_relocalization.yaml
#   relocalization_period_sec: 3.0          定位触发周期 (秒)
#   enable_hibernate_after_localized: true  定位成功后休眠 (省 GPU)
#   top_k_candidates: 10                    全局描述子候选数
#   max_descriptor_distance: 1.0            描述子距离上限
#   auto_retry_until_localized: true        失败自动重试
#   verifier_result_timeout_sec: 30.0       验证超时
#   model: ResNet34 + NetVLAD               (checkpoint: CNN_weight/model_best.pth.tar)
#   BEV 参数: range=40m, resolution=0.4m, variant=A_all

# ---- TEASER 定位 ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/teaser_feature_relocalization.yaml
#   enable_initial_global_search: false     ← BEVPlace 模式下关闭
#   enable_local_tracking: true             ← 局部跟踪 (GICP every 4s)
#   enable_global_recovery_after_local_tracking_lost: true  ← BEVPlace 备份
#   relocalization_period_sec: 4.0         局部跟踪触发周期 (秒)
#   local_submap_duration_sec: 3.0         局部子图累积时长
#   local_submap_radius_m: 18.0            局部子图半径
#   local_tracking_failure_threshold: 3    连续失败 → GLOBAL_RECOVERY
#   small_gicp_num_threads: 6              GICP 线程数 (Jetson: 2)
#   gicp_max_iterations: 64                GICP 迭代次数
#   gicp_max_correspondence_distance: 1.25 GICP 对应点距离上限
#   max_fitness_score: 0.30               GICP fitness 上限
#   min_overlap_ratio: 0.40               GICP 重合率下限
#   max_map_odom_jump_m: 0.6              稳态跳变检测 (米)

# Jetson 调优: teaser_feature_relocalization_jetson.yaml (更少线程/点数)

# ---- FAST-LIO 去畸变 (2026.08 优化) ----
# 配置文件: ~/cleaner/src/rsairy_to_livox_bridge/config/fastlio_rsairy_livox.yaml
#   point_filter_num: 10        ← 6→10, 减少输入点
#   filter_size_surf: 1.2       ← 0.8→1.2, 稀疏体素
#   filter_size_map: 1.2        ← 0.8→1.2
#   cube_side_length: 100.0     ← 300→100, 限制 ikd-Tree 体积
#   det_range: 30.0             ← 60→30, 室内不需要远距离
#   effect_map_en: false        ← 不发布效果地图
#   max_iteration: 2            ICP 迭代次数 (不变)

# ---- Nav2 导航 ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/nav2_teaser_wheel_odom_params.yaml
#   robot_base_frame: base_footprint       ← 轮速模式
#   odom_topic: /odom
#   controller: DWB (默认) 或 RPP / MPPI

# 其他 Nav2 参数文件:
#   nav2_smac_lattice_diff_params.yaml  ← SmacLattice + RPP (FAST-LIO odom)
#   nav2_smac_lattice_dwb_params.yaml   ← SmacLattice + DWB (FAST-LIO odom)
#   nav2_smac_lattice_mppi_params.yaml  ← SmacLattice + MPPI (FAST-LIO odom)
#   nav2_teaser_params.yaml             ← Navfn + RPP (FAST-LIO odom)

# ---- 底盘 (turn_on_robot) ----
# 源码: ~/cleaner/src/turn_on_robot/src/serial_connect.cpp
#   Wheel_Distance  = 0.544m            轮间距
#   Wheel_Diameter  = 0.21m             轮径
#   Motor_Gear_Ratio = 20               减速比
#   Motor_Pole_Pair  = 5                极对数
#   ERPM → speed: wheel_rpm = ERPM / 100
#                  wheel_mps = wheel_rpm × (π × 0.21) / 60

# ---- odom bridge ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/fastlio_odom_bridge.yaml
#   enable_odom_input: false     ← 轮速模式 (不订阅 FAST-LIO /Odometry)
#   publish_tf: false            ← 轮速模式 (serial_connect 已发布 odom→base_footprint)
#   publish_odom: false          ← 轮速模式 (serial_connect 已发布 /odom)
#   republish_body_cloud: true   ← 坐标转换后发布 /cloud_registered_imu

# ---- 示教路径录制 (path_recorder) ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/path_recorder.yaml
#   auto_record: true           自动检测 /cmd_vel 开始/停止
#   idle_timeout: 3.0           cmd_vel 无输入超时自动停止 (秒)
#   record_rate: 10.0           采样频率 (Hz)
#   min_point_distance: 0.05    最小采样距离 (m)
#   simplify_epsilon: 0.02      Douglas-Peucker 简化精度 (m)

# ---- 多点临时停靠点 (waypoint_docking) ----
# 配置文件: ~/cleaner/src/fastlio_nav2_localization/config/waypoint_docking.yaml
#   arrive_tolerance: 0.2      到达判定距离 (m)
#   arrive_yaw_tolerance: 0.25 到达判定角度 (rad)
#   default_stay_sec: 5.0      默认停靠时长 (s)
#   dock_rate: 10.0            状态机循环频率 (Hz)

# ---- 覆盖清扫 ----
# coverage_planner:
#   coverage_width: 0.55    覆盖宽度 (m)
#   swath_angle: -1.0       扫线角度 (度), 负值=自动最优
#   turn_type: dubins       转弯类型
# pure_pursuit_follower:
#   lookahead_base          基础前视距离 (m)
#   max_speed: 0.5          最大线速度 (m/s)
#   obstacle_stop_dist      障碍检测停止距离 (m)


# ============================================================================
# 7. 备选: AMCL 定位链路 (scrubber_ws 旧方案)
# ============================================================================
#
# 使用:
#   - turn_on_robot 轮速 odom (/odom, odom→base_footprint)
#   - rslidar_sdk 原生点云 → pointcloud_to_laserscan → /scan
#   - AMCL 粒子滤波定位 (2D, 2000 粒子)
#   - Nav2 导航
#
# 与 TEASER/BEVPlace 方案的区别:
#   - AMCL 是 2D 概率定位 (x, y, yaw), TEASER 是 3D 优化定位 (6DoF)
#   - AMCL 需要 /scan (LaserScan), TEASER 需要点云 (PointCloud2)
#   - AMCL 轻量但无法处理坡度/6DoF 位姿, TEASER 重但精确
#   - BEVPlace 全局定位比 AMCL global_localization 更可靠 (深度学习 vs 粒子散布)

source ~/scrubber_ws/install/setup.bash

# 终端1: 雷达桥接 + FAST-LIO (提供点云)
ros2 launch rsairy_to_livox_bridge rsairy_fastlio_bridge_launch.py rviz:=false

# 终端2: 点云 → LaserScan
ros2 launch rsairy_to_livox_bridge pointcloud_to_laserscan_launch.py

# 终端3: Nav2 (AMCL + 地图 + 导航 + RViz)
ros2 launch cover navigation_launch.py \
  map_yaml:=~/cleaner/mapping_sessions/<session_name>/elevation_nav2_static_map.yaml

# 一键启动:
ros2 launch cover bringup_all_launch.py \
  map_yaml:=~/cleaner/mapping_sessions/<session_name>/elevation_nav2_static_map.yaml


# ============================================================================
# 8. 可用 launch 文件索引
# ============================================================================
#
# ~/cleaner/src/fastlio_nav2_bringup/launch/
#   nav2_bevplace_navigation.launch.py           ← ★ 主入口 (BEVPlace+TEASER+Nav2)
#
# ~/cleaner/src/fastlio_nav2_localization/launch/
#   nav2_bevplace_bringup_launch.py              ← BEVPlace+TEASER 定位链
#   nav2_teaser_bringup_launch.py                ← 纯 TEASER+Nav2 (无 BEVPlace)
#   nav2_teaser_wheel_odom_bringup_launch.py       ← TEASER + 轮速 odom
#   nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py ← raw LiDAR + 轮速
#   fastlio_teaser_localization_launch.py          ← 纯定位 (无 Nav2)
#   fastlio_teaser_localization_jetson_launch.py   ← Jetson 调优纯定位
#   pcd_relocalization_launch.py                   ← PCD GICP/NDT 定位 (备选)
#   teaser_feature_relocalization_launch.py        ← TEASER 单节点
#   fastlio_odom_bridge_launch.py                  ← odom 桥接单节点
#   raycast_occupancy_grid_launch.py               ← Raycast 占据栅格生成
#   bevplace_relocalization_launch.py              ← BEVPlace 定位单节点
#   path_recorder_launch.py                        ← ★ 示教路径录制
#   path_replay_launch.py                          ← ★ 路径回放
#   waypoint_docking_launch.py                     ← ★ 多点临时停靠点
#
# ~/cleaner/src/fastlio_loop_backend/launch/
#   rsairy_fastlio_loop_launch.py                ← 在线建图+回环
#   bevplace_offline_loop_launch.py              ← BEVPlace 回环+验证+优化 (一键)
#   map_rebuilder_launch.py                      ← 地图重建 (Step 1)
#   corrected_map_builder_launch.py              ← 校正地图 (Step 4)
#   dynamic_map_cleaner_launch.py                ← 动态点清理 (Step 5)
#   elevation_map_builder_launch.py              ← 高程+Nav2 栅格 (Step 6)
#   pose_graph_optimizer_offline_launch.py       ← GTSAM 位姿优化
#   loop_geometric_verifier_launch.py            ← GICP 几何验证
#   offline_keyframe_replayer_launch.py          ← 离线轨迹回放+RViz
#
# ~/scrubber_ws/src/cover/launch/
#   area_recorder_launch.py                      ← 边界录制
#   coverage_planner_launch.py                   ← 覆盖路径生成
#   pure_pursuit_follower_launch.py              ← 纯跟踪执行
#   navigation_launch.py                         ← AMCL+Nav2 导航
#   bringup_all_launch.py                        ← odom+传感器+Nav2 一键启动

SESSION=mapping_sessions/2026-07-18_14-39-09
bevplace持续定位
ros2 launch fastlio_nav2_localization nav2_bevplace_bringup_launch.py  \
  session_dir:=mapping_sessions/2026-08-27_10-33-50

becplace+teaser定位
ros2 launch fastlio_nav2_localization nav2_bevplace_bringup_launch.py \
  session_dir:=mapping_sessions/2026-08-27_10-33-50 \
  start_local_tracking:=true
  
bevplace初始定位
ros2 launch fastlio_nav2_localization nav2_bevplace_initial_only_launch.py  use_imu_fusion:=true \
  session_dir:=mapping_sessions/2026-08-27_10-33-50

FASTLIO
ros2 launch fastlio_nav2_localization nav2_teaser_bringup_launch.py \
  session_dir:=/home/yu/cleaner/mapping_sessions/2026-08-27_10-33-50


ros2 launch fastlio_nav2_localization nav2_bevplace_bringup_launch.py use_imu_fusion:=true



#录制路径和停靠点
ros2 launch fastlio_nav2_localization teach_record_launch.py

# 遥控走完整圈 —— 一动就自动开始录路线
# 途中每个停靠位置：
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger

# 走完手动结束路线：
ros2 service call /path_recorder/finish std_srvs/srv/Trigger

# 停靠点保存：
ros2 service call /waypoint_docking/save std_srvs/srv/Trigger


ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
  route_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
  points_file:=mapping_sessions/导航log/dock_points_2026-08-17_15-09-32.yaml \
  max_speed:=0.5 
ros2 service call /waypoint_docking/start std_srvs/srv/Trigger

python3 src/fastlio_nav2_localization/scripts/yaw_turn_calibration.py

yu@yu-desktop:~/cleaner$ ros2 topic echo /fastlio_nav2/bevplace/status --full-length
data: BEVPlace++匹配失败：第 4 次候选未通过 small_gicp，等待 odom 运动或静止重试周期后使用最新点云重试。详情=[BEVPlace++匹配失败：small_gicp 验证未通过；bevplace_verifier reject no_verified_candidate rank=1 id=1000 reason=fitness fitness=1.171 overlap=0.356,rank=2 id=999 reason=fitness,overlap fitness=1.122 overlap=0.337,rank=3 id=1001 reason=fitness fitness=1.133 overlap=0.356]
---
data: waiting_local_submap recent_frames=1
---
data: auto_retry stationary_timeout=27.4s use_latest_cloud_without_motion
---
data: auto_retry attempt=5 use_latest_cloud stamp=1789719408525479799 frames=40
---
data: reject_ransac id=1092 desc=0.2431 inliers=16 ratio=0.08
---
data: reject_ransac id=1032 desc=0.2447 inliers=35 ratio=0.19
---
data: reject_ransac id=1090 desc=0.2523 inliers=14 ratio=0.07
---
data: reject_ransac id=1000 desc=0.2531 inliers=23 ratio=0.12
---
data: reject_ransac id=999 desc=0.2545 inliers=29 ratio=0.15
---
data: reject_ransac id=997 desc=0.2569 inliers=28 ratio=0.15
---
data: reject_ransac id=1001 desc=0.2586 inliers=24 ratio=0.13
---
data: reject_ransac id=1091 desc=0.2628 inliers=15 ratio=0.08
---
data: reject_ransac id=998 desc=0.2630 inliers=27 ratio=0.14
---
data: reject_ransac id=1033 desc=0.2636 inliers=32 ratio=0.17
---
data: verifier_source_cloud raw_points=632894 sent_points=1408 bytes=16896 voxel=0.40m qos=RELIABLE
---

