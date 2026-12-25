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

# 0) 先停掉所有往 can0 写东西的进程（含 turn_on_robot），
#    否则接口一起来又被待发帧打回 bus-off
sudo pkill -f turn_on_robot

# 1) 复位 mttcan 驱动（关键：光 down/up 清不掉 echo_skb 卡死）
echo c310000.mttcan | sudo tee /sys/bus/platform/drivers/mttcan/unbind
echo c310000.mttcan | sudo tee /sys/bus/platform/drivers/mttcan/bind

# 2) 重新拉起接口，restart-ms 100 让以后 bus-off 能自愈（原来是 0，不自愈）
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 restart-ms 100
sudo ip link set can0 up
ip -details -statistics link show can0   # 期望 state UP(ERROR-ACTIVE)、TX 计数开始涨

# ============================================================================
# 0. 准备工作 (所有模式共用)
# ============================================================================

# ----- 打开 CAN -----
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up

# ----- 底盘驱动 (轮速 odom + 电机控制) -----
# 启动后发布 /odom + odom→base_footprint TF, 订阅 /cmd_vel 驱动电机
# 底盘自带 cmd_vel 看门狗: 断流 500ms 后目标占空比归零并按 τ 平滑刹车,
# 所以到点/退出/遥控松手后不会保持最后占空比继续爬。
# 遇障处理不在本层: 导航由 RPP 控制器内部做停车判断, 手控靠操作员。
ros2 run turn_on_robot turn_on_robot --ros-args -p publish_tf:=false

# ----- 轮速闭环 (duty 模式, 默认开启, 但只作用于导航跟踪) -----
#   闭环只在 /path_tracking/active=true(导航跟踪中)时启用; 手控默认走原开环:
#     target duty = cmd_vel × DUTY_GAIN (原地转再抬到 rotate_breakaway_duty),
#     然后过 0.6s 输出低通(duty_smooth_divisor) —— 即原来的开环手感。
#   注意: 判定唯一依据是 /path_tracking/active。nav2/RPP 直接发 cmd_vel 的玩法
#     没有人发这个话题, 会被当成手控走开环; 要用闭环需让那一路也发布 true。
#   manual_open_loop=false 可让手控也走闭环。
# 同一占空比下左右轮稳态转速不同(随负载 0.98~1.008), 固定 right_wheel_gain
# 只能补偿一个工作点。每轮独立 PI + 前馈, 两轮锁定同一目标轮速:
#   cmd_vel → 目标 erpm (1 m/s ≈ 8553 erpm) → ff + Kp·e + Ki∫e → duty
#   ff = sign(sp)·(dz + ff·|sp|), Kp/Ki 只修残差; 发送节奏仍是 10Hz。
#   反馈超过 300ms 未更新 → 退化为纯前馈并告警(不会把车推到满占空比)。
#   原地转默认走开环(rotate_open_loop=true), 且**完全复用手控那条路**
#   (rotate_openloop_manual_like=true, 默认):
#     duty = Cmd_Vel_To_Duty(vx, wz)  ← 与手控同一个函数
#          = (vx ± wz·d/2·turn_scale)×DUTY_GAIN, 右轮再乘 right_wheel_gain,
#            |vx|<0.01 且 |wz|>0.02 时每轮抬到 ±rotate_breakaway_duty(120);
#     然后过与手控同一个 0.6s 输出低通(duty_smooth_divisor)。
#   → 跟踪时看到的原地转和手控逐位一致: 起步是 ~1.2s 的平滑爬坡(不是一拍跳满),
#     ω 再小也不会掉回静摩擦死区(120 地板常驻), 不会出现 10Hz 方波抖动。
#   代价: ω<0.67 时实际转速都被顶到 ~0.73 rad/s(手控本来也是这样, 已习惯);
#     follower 的过冲预判用实测 yaw_rate, 会提前松手, 不会转过头。
#   rotate_openloop_manual_like=false 才用实测反解映射(更"准"但低速会抖):
#     duty = sign(v)·(rotate_openloop_dz + rotate_openloop_duty_per_mps·|v|)
#          = sign(v)·(40 + 455·|v|)   ← 实测 erpm≈18.8·duty−751 反解
#     例: ω=0.4 → 84 duty(实测稳态 84~86); ω=0.15 → 56 duty。
#     只在两轮都还没转起来(|fb|<pid_breakaway_erpm 且未反向滑行)时踢到 120。
#     ⚠ ω<0.2 时映射值贴在静摩擦死区边上, 轮子会停下→踢腿→停下(10Hz 抖),
#       2026-10-27 实车验证过, 所以默认关闭。
#   开环原地转不调用轮速环, 所以 ff / rotate_ff_offset / 起步助力都不参与,
#   轮速只用来算 odom。诊断日志里这些行 pid_active=0, 看 target_*/smoothed_* 两列;
#   闭环行 pid_active=1, 才看 sp/fb/ff/p/i/u 列。
#   rotate_open_loop=false 退回「原地转也闭环」, 才启用下面这套:
#   原地转横拖摩擦比直行大: 0.0877 的斜率在 ω=0.4(821 erpm)只给 72 duty, 实测稳态
#   要 ~85 duty(积分原本要 2s 才补上)。rotate_ff_offset(默认14) 只对纯旋转生效。
#   起步助力 rotate_breakaway_duty(默认120) 不是常驻前馈下限, 而是两段助力:
#     a) 轮速 < pid_breakaway_erpm → 补到 120 duty, 冲过静摩擦;
#     b) 转起来但设定值还在爬坡 → 撑在目标稳态前馈 ff·|sp_target|+rotate_ff_offset
#        (默认 ~86 duty)。到目标附近(5%/25 erpm)才释放, 无台阶。
#   助力/撑坡期间冻结积分, 免得按「人为抬高的输出」把积分学反。
#   设定值低通(duty_smooth_divisor, τ=divisor×20ms, 默认0.6s)默认只在
#   「/path_tracking/active=true 且非原地转」的导航行驶段启用
#   (RPP 走直线也会输出小幅 wz 修航向, 所以用 !pure_rotate 判断, 不是 |wz|≤阈值):
#     - 手控: 不滤波, 指令一步到位, 跟手;
#     - 导航原地转: 不滤波, 否则起步慢半拍还会和起步助力打架;
#     - 导航直行/弧线/到点停车: 滤波, 加速/减速平顺.
#   不滤波时积分另加「轮速也要接近设定值(fb_settled)」门控, 防止把加速段
#   的大误差当稳态误差积分而冲过头。sp_smooth_tracking_straight_only=false
#   可退回旧行为(所有模式都低通)。
# 起步对称锁(2026-10-27): 原地转是两轮反向, 转入直行时过零清积分只清「反向过
#   的那只轮」, 另一只保留上一段直行学到的偏置(实测 -50 duty)。于是起步头 1~2s
#   两轮差 20~40 duty, 每段直线开头都朝「上一次转向的反方向」甩 2~8°(日志实测
#   一次 -8°), 而 in_place 直行 ω≡0 不修航向, 13m 直线能偏出 1.8m。
#   现在离开原地转时记下两轮积分的平均, 之后 2s(10Hz×20) 把两轮锁成同一个值,
#   只在有运动命令时施加(中间的「停稳」段照常衰减/清零)。
#   验证: 每段直行头 2s 的 CSV 里 i_left≈i_right, 且 机头 不动(或只动 <1°)。
# 运行时调参(先看控制日志里的 sp/fb/ff/p/i/u 列再动):
#   ros2 param set /serial_can_bridge_node pid_enable false       # 回原开环 A/B
#   ros2 param set /serial_can_bridge_node pid_kp_right 0.06      # duty per erpm
#   ros2 param set /serial_can_bridge_node pid_ff_right 0.0877    # 前馈斜率
#   ros2 param set /serial_can_bridge_node pid_dz_right 0         # 死区前馈(低速起步无力时加20~50)
#   ros2 param set /serial_can_bridge_node pid_ki_right 0.20      # duty/(erpm·s)
#   ros2 param set /serial_can_bridge_node manual_open_loop false   # 手控也走闭环
#   ros2 param set /serial_can_bridge_node rotate_open_loop false   # 原地转改回闭环
#   ros2 param set /serial_can_bridge_node rotate_openloop_manual_like false  # 原地转改用实测反解映射
#   ros2 param set /serial_can_bridge_node rotate_breakaway_duty 120.0  # 原地转地板/破静摩擦踢腿
#   ros2 param set /serial_can_bridge_node rotate_openloop_duty_per_mps 455.0  # 开环原地转斜率 duty/(m/s)
#   ros2 param set /serial_can_bridge_node rotate_openloop_dz 40.0              # 开环原地转死区偏置 duty
#   ros2 param set /serial_can_bridge_node rotate_ff_offset 14.0        # 仅闭环原地转的稳态偏置
#   ros2 param set /serial_can_bridge_node pid_breakaway_erpm 80.0      # 仅闭环原地转的助力阈值
#   ros2 param set /serial_can_bridge_node pid_assist_rise_per_s 600
#   ros2 param set /serial_can_bridge_node pid_assist_fall_per_s 400
#   ros2 param set /serial_can_bridge_node sp_smooth_tracking_straight_only false  # 回旧行为
#   ros2 param set /serial_can_bridge_node duty_smooth_divisor 30  # 仅影响导航直行段 τ=0.6s
# 左轮同名参数把 _right 换成 _left。right_wheel_gain/right_deadzone_rev
# 在闭环下不再参与(执行侧偏置由积分项学习), 保留只为快速回退。

# ----- 键盘遥控 (备用, 手动绕边界/回充电桩) -----
export ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI=file:///home/yu/cleaner/src/fastlio_nav2_localization/config/cyclonedds_localhost.xml
ros2 run keyboard_control keyboard_control
# 按键: i=前进  ,=后退  j=左转  l=右转  u/o=斜行  space=急停
#       q/z=加减速  w/x=调线速度  e/c=调角速度  b=切模式


# ============================================================================
# 1. 离线预处理: 在线 SLAM → 后处理 → 导航可用地图
# ============================================================================
# 传感器两套版本 (RSAIRY / Livox MID-360S): 完整对照启动顺序见 1.5 节;
# 本节 A/B 步骤默认按旧版 RSAIRY 写。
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
# 1.5 两套传感器完整流程: RSAIRY(旧) / Livox MID-360S(新)
# ============================================================================
#
# 两套并存, 旧文件一行未改, 按启动参数/配置选版本:
#   版本 A  RSAIRY   : rslidar_sdk, 话题 /rslidar_points + /rslidar_imu_data,
#                      地图坐标 z 前 / x 左 / y 上
#   版本 B  Livox    : livox_ros_driver2, 话题 /livox/lidar(CustomMsg) + /livox/imu,
#                      雷达装车体顶部中间 (x 前 / y 左 / z 上), 地图坐标 ROS 标准
#
# 差异速查 (其余步骤完全相同):
#   建图 launch      A: rsairy_mapping.launch.py      B: mid360_mapping.launch.py
#   FAST-LIO 配置    A: rsairy.yaml                   B: mid360_top_center.yaml
#   B2 BEV 数据集    A: 默认                          B: 加 --source-* x/y/z 符号全 +1
#   B3 几何验证      A: 默认                          B: loop_geometric_verifier_livox.yaml + 轴参数
#   B5 动态剔除      A: 默认                          B: dynamic_map_cleaner_livox.yaml
#   B6 高程图        A: 默认                          B: elevation_map_builder_livox.yaml
#   B7 栅格          A: 默认                          B: raycast_occupancy_grid_livox.yaml
#   关键帧/位姿图/地图产物/session 结构: 两套完全相同
#
# 改过代码或新增配置后先重编译并 source:
#   cd ~/cleaner && colcon build --symlink-install --packages-select \
#     fast_lio fastlio_loop_backend fastlio_nav2_localization fastlio_robot_description
#   source install/setup.bash

# ----------------------------------------------------------------------------
# 1.5.1 准备工作 (两套完全相同, 每个终端都要执行)
# ----------------------------------------------------------------------------
cd ~/cleaner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI=file:///home/yu/cleaner/src/fastlio_nav2_localization/config/cyclonedds_localhost.xml

df -h /home/yu          # 磁盘: 长跑关键帧很吃盘 (12-05 写满导致停车)

# CAN + 底盘 (遥控建图需要)
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
ros2 run turn_on_robot turn_on_robot --ros-args -p publish_tf:=false

# 键盘遥控 (另一个终端, 环境同上)
ros2 run keyboard_control keyboard_control

# ----------------------------------------------------------------------------
# 1.5.2 版本 A: RSAIRY 建图启动
# ----------------------------------------------------------------------------
SESSION=mapping_sessions/$(date +%Y-%m-%d_%H-%M-%S)
echo $SESSION
ros2 launch fast_lio rsairy_mapping.launch.py output_dir:=$SESSION

# 启动 10 秒内应看到:
#   rslidar_sdk: 点云开始发布
#   [FAST-LIO IMU init done] + Initialize the map kdtree
#   [keyframe_saver_node]: Saved keyframe 000000 (first): points=...

# ----------------------------------------------------------------------------
# 1.5.3 版本 B: Livox MID-360S 建图启动
# ----------------------------------------------------------------------------
# 驱动网络配置在 src/livox_ros_driver2/config/MID360s_config.json:
#   本机 eno1 = 192.168.1.50, 雷达 = 192.168.1.133
# 前置检查 (另一个终端, 环境同上):
ros2 topic hz /livox/lidar       # 期望 ~10 Hz
ros2 topic hz /livox/imu         # 期望 ~200 Hz

SESSION=mapping_sessions/$(date +%Y-%m-%d_%H-%M-%S)
echo $SESSION
ros2 launch fast_lio mid360_mapping.launch.py output_dir:=$SESSION
# 无显示器/远程: 加 rviz:=false

# 启动 10 秒内应看到:
#   livox_lidar_publisher: successfully enable Livox Lidar imu, ip: 192.168.1.133
#   [FAST-LIO IMU init done] mean_acc=[...0.997...] grav=[... -9.8](z 轴向上)
#   [keyframe_saver_node]: Saved keyframe 000000 (first): points=...

# ----------------------------------------------------------------------------
# 1.5.4 建图操作要点 (两套相同)
# ----------------------------------------------------------------------------
#   1. 全程速度 <= 0.1 m/s
#   2. 拐角/坡道处原地转, 有条件时车头横向扫一段
#   3. 走闭合回环; 每走一小圈回到起点闭合一次
#   4. 坡道上下各慢扫一遍
#   走完 Ctrl+C (不要 kill -9 整个 launch, 会留孤儿进程)

# ----------------------------------------------------------------------------
# 1.5.5 建图后检查 (两套相同)
# ----------------------------------------------------------------------------
ls -l $SESSION
ls $SESSION/keyframes | wc -l          # 关键帧数 (0.5m 或 15° 一个)
tail -3 $SESSION/poses_raw.txt
ls $SESSION/log
head -3 $SESSION/log/fastlio_runtime_log.csv
pgrep -af 'livox_ros_driver2_node|rslidar_sdk_node|fastlio_mapping'   # 期望为空

# 可选: 先重建点云看质量 (两套相同)
ros2 launch fastlio_loop_backend map_rebuilder_launch.py \
  session_dir:=$SESSION poses_file:=poses_raw.txt output_pcd:=raw_map.pcd

# ----------------------------------------------------------------------------
# 1.5.6 离线后处理 8 步
# ----------------------------------------------------------------------------
# 建议在 GPU 工作站跑; 在机器人上跑会慢 (B2/B3 需要 CUDA PyTorch).
cd ~/cleaner
source /opt/ros/humble/setup.bash
source install/setup.bash
SESSION=mapping_sessions/2026-XX-XX_XX-XX-XX      # 换成实际 session
# 注意: 下面所有 config:= 都写成绝对路径, 不再依赖这两个变量。
# 曾经的坑: 从 B6 开始复制命令、没先执行变量定义时, $LOOP_SHARE 为空,
# 路径变成 /config/xxx_livox.yaml, launch 只打一句
#   [WARNING] Parameter file path is not a file: /config/xxx_livox.yaml
# 然后照常启动, 用默认的 RSAIRY 轴参数跑完 —— 不会报错, 但产物是错的(2D 图会成一条长条)。
LOOP_SHARE=$(ros2 pkg prefix fastlio_loop_backend)/share/fastlio_loop_backend
NAV_SHARE=$(ros2 pkg prefix fastlio_nav2_localization)/share/fastlio_nav2_localization

# ---- B1 原始位姿拼图 (两套相同) ----
ros2 launch fastlio_loop_backend map_rebuilder_launch.py \
  session_dir:=$SESSION poses_file:=poses_raw.txt output_pcd:=raw_map.pcd

# ---- B2 BEVPlace 数据集 ----
# A RSAIRY (轴用默认 z/x/y, 符号 -1/-1/+1):
python3 src/fastlio_nav2_localization/scripts/bevplace_prepare_dataset.py \
  --session-dir $SESSION \
  --poses-file poses_raw.txt \
  --output-dir $SESSION/bevplace_prepared_accum2 \
  --accumulate-neighbor-keyframes 2
# B Livox (轴必须显式给 x/y/z, 符号全 +1; 否则 BEV 图错):
python3 src/fastlio_nav2_localization/scripts/bevplace_prepare_dataset.py \
  --session-dir $SESSION \
  --poses-file poses_raw.txt \
  --output-dir $SESSION/bevplace_prepared_accum2 \
  --accumulate-neighbor-keyframes 2 \
  --ceiling-z-m 3.0 \
  --source-forward-axis x --source-left-axis y --source-up-axis z \
  --source-forward-sign 1 --source-left-sign 1 --source-up-sign 1
# 若目录里已有旧 manifest, 先 rm -rf $SESSION/bevplace_prepared_accum2

# ---- B3 BEVPlace 回环 + GICP 验证 + 位姿图优化 ----
# A RSAIRY:
ros2 launch fastlio_loop_backend bevplace_offline_loop_launch.py \
  session_dir:=$SESSION run_optimizer:=true
# B Livox:
ros2 launch fastlio_loop_backend bevplace_offline_loop_launch.py \
  session_dir:=$SESSION \
  config:=$HOME/cleaner/install/fastlio_loop_backend/share/fastlio_loop_backend/config/loop_geometric_verifier_livox.yaml \
  source_forward_axis:=x source_left_axis:=y source_up_axis:=z \
  source_forward_sign:=1.0 source_left_sign:=1.0 source_up_sign:=1.0 \
  run_optimizer:=true
# 产出: poses_optimized.txt + loop_edges_bevplace_A_all*.txt
# 候选为 0 时不会崩: 优化器按零回环输出 poses_optimized = 原始位姿 (会打 WARN)

# ---- B4 用优化后位姿重建地图 (两套相同) ----
ros2 launch fastlio_loop_backend corrected_map_builder_launch.py session_dir:=$SESSION

# ---- B5 动态物体剔除 ----
# A RSAIRY:
ros2 launch fastlio_loop_backend dynamic_map_cleaner_launch.py \
  session_dir:=$SESSION poses_file:=poses_optimized.txt
# B Livox:
ros2 launch fastlio_loop_backend dynamic_map_cleaner_launch.py \
  session_dir:=$SESSION poses_file:=poses_optimized.txt \
  config:=$HOME/cleaner/install/fastlio_loop_backend/share/fastlio_loop_backend/config/dynamic_map_cleaner_livox.yaml
# 产出: red_yellow_removed_map.pcd / voxel_probability_map.* / dynamic_voxels.csv
# 注意: 该节点按 poses + keyframes 自行重建, 没有 input_pcd 参数

# ---- B6 高程图 -> Nav2 静态栅格 ----
# A RSAIRY:
ros2 launch fastlio_loop_backend elevation_map_builder_launch.py \
  session_dir:=$SESSION input_pcd:=red_yellow_removed_map.pcd
# B Livox:
ros2 launch fastlio_loop_backend elevation_map_builder_launch.py \
  session_dir:=$SESSION input_pcd:=red_yellow_removed_map.pcd \
  config:=$HOME/cleaner/install/fastlio_loop_backend/share/fastlio_loop_backend/config/elevation_map_builder_livox.yaml
# 产出: elevation_nav2_static_map.yaml/.pgm

# ---- B7 (可选) Raycast 占据栅格 ----
# A RSAIRY:
ros2 launch fastlio_nav2_localization raycast_occupancy_grid_launch.py session_dir:=$SESSION
# B Livox (地面先验 -0.50, 雷达实测离地约 0.50m):
ros2 launch fastlio_nav2_localization raycast_occupancy_grid_launch.py \
  session_dir:=$SESSION \
  config:=$HOME/cleaner/install/fastlio_nav2_localization/share/fastlio_nav2_localization/config/raycast_occupancy_grid_livox.yaml

# ---- B8 导航用 BEV 库 (必须用优化后位姿重建) ----
# A RSAIRY:
python3 src/fastlio_nav2_localization/scripts/bevplace_prepare_dataset.py \
  --session-dir $SESSION --poses-file poses_optimized.txt \
  --output-dir $SESSION/bevplace_prepared_accum2 --accumulate-neighbor-keyframes 2
# B Livox:
python3 src/fastlio_nav2_localization/scripts/bevplace_prepare_dataset.py \
  --session-dir $SESSION --poses-file poses_optimized.txt \
  --output-dir $SESSION/bevplace_prepared_accum2 --accumulate-neighbor-keyframes 2 \
  --ceiling-z-m 3.0 \
  --source-forward-axis x --source-left-axis y --source-up-axis z \
  --source-forward-sign 1 --source-left-sign 1 --source-up-sign 1
# Livox 运行时用 B_no_ceiling 变体（ceiling_z_m=3.0）：库和查询都裁掉 >3m 的天花板，
# 所以描述子要抽 B_no_ceiling 目录；RSAIRY 仍用 A_all（如果要换回 A_all 就改上面 --bev-dir）。
# 重要: 上面 prepare 只重写 bev_imgs + manifest, **不会更新 descriptors_bevplace.npz**。
# 运行时 bevplace 节点要求 manifest 和 descriptors 是同一批图算出来的, 否则检索退化。
# 所以重建完库必须再抽一次描述子 (GPU, 3572 帧约 5~6 分钟; 不抽就会用到旧位姿算的描述子):

cd /home/yu/cleaner
.venv/bevplace/bin/python src/fastlio_nav2_localization/scripts/bevplace_extract_descriptors.py \
  --bev-dir mapping_sessions/2026-12-15_10-29-08/bevplace_prepared_accum2/B_no_ceiling \
  --checkpoint CNN_weight/model_best.pth.tar \
  --bevplace-code-dir src/fastlio_nav2_localization/scripts

# 不做这步会出现「匹配成功但位置错 3~8 m」

# ---- 产物检查 ----
ls -lh $SESSION/*.pcd $SESSION/poses_optimized.txt
grep -c "" $SESSION/loop_edges_bevplace_A_all.txt
# 打开 elevation_nav2_static_map.pgm 看墙体连续; 若整张镜像/旋转 90°, 说明轴参数用错了版本

# ----------------------------------------------------------------------------
# 1.5.7 常见错误
# ----------------------------------------------------------------------------
#   bind failed / Init lds lidar fail        -> MID360s_config.json 的 host_ip 不是本机网口 IP
#   Can not get index, lidar type:8          -> 雷达 IP 不对 (查 arp), 现为 192.168.1.133
#   没有 /livox/lidar                        -> 上一轮驱动残留占用端口, pgrep 后 kill
#   关键帧不涨                               -> 车没动 (0.5m/15° 才存一帧) 或 /Odometry 没发
#   B3 优化器 exit -6                        -> 旧版本 bug, 现已改成 WARN + 正常退出
#   地图镜像/旋转 90°                        -> 离线配置用了另一套传感器的轴参数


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
# 模式F: BEVPlace 初始定位一次 + FAST-LIO 当里程计 (持续定位靠 FAST-LIO)
# ----------------------------------------------------------------------------
# 链路:
#   BEVPlace 全局检索 → verifier(small_gicp) → 发布一次 map->odom, 之后 20Hz 重发固定值
#   FAST-LIO (scan_to_map_enable=true) → /Odometry
#     → fastlio_odom_to_base_node → TF odom->base_link + /fastlio_nav2/odom
# 不用 TEASER 局部跟踪, 不用轮速/EKF; map->odom 固定, 全局位姿随 FAST-LIO 漂移.
# odom/TF 跟原生点云同频 (10Hz, 驱动跟不上时 5~6Hz), nav2_tf_max_age_sec 放宽到 0.5.
#
# 前提1: 底盘必须 publish_tf:=false, 否则和 odom bridge 抢 odom->base_link.
# 前提2: 底盘必须和 launch 用同一套 DDS 网络 —— 都走回环 (ROS_LOCALHOST_ONLY=1).
#
# 为什么必须 localhost-only:
#   本机 eno1 是 100Mbps/MTU1500, ROS2 默认把节点间流量全发到 eno1. 单帧点云 2.2MB,
#   10Hz × 2 个订阅者 ≈ 20MB/s, 链路被打到 98%; 驱动发送线程阻塞在 sock_alloc_send_pskb,
#   每帧 publish 180ms → 只能发 5.5Hz → 队列积压 → 点云比 IMU 晚约 970ms, 超过 FAST-LIO
#   的 500ms 实时门限, 每帧都被 STALE_BEHIND_IMU 丢掉 → 没有 /Odometry /cloud_registered_body
#   → BEVPlace 报「定位点云断流」. 走回环后延迟降到 ~100ms, 驱动能跑满 10Hz.
#   副作用: 笔记本远程 ros2 topic/RViz 看不到话题. 需要远程时给 launch 加
#   dds_localhost_only:=false (但点云链路会重新退化, 只适合排查).
#
# 启动底盘 (两个环境变量都必须带, 和 launch 里 SetEnvironmentVariable 设的完全一致):
#   ROS_LOCALHOST_ONLY=1        让底盘也走回环, 否则它和 launch 里的节点互相看不见,
#                               Nav2 的 /cmd_vel 到不了底盘, 底盘回的 /odom 也收不到;
#   CYCLONEDDS_URI              lo 不是 multicast-capable, participant index 默认只到 10,
#                               本 launch 近 20 个节点会有一半报
#                               "Failed to find a free participant index" 起不来;
#                               XML 把上限提到 120 (见 config/cyclonedds_localhost.xml).
export ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI=file:///home/yu/cleaner/src/fastlio_nav2_localization/config/cyclonedds_localhost.xml
ros2 run turn_on_robot turn_on_robot --ros-args -p publish_tf:=false
# 启动导航 (launch 内部已自动设置这两个环境变量, 不用再 export):
ros2 launch fastlio_nav2_localization nav2_bevplace_fastlio_odom_launch.py \
  session_dir:=mapping_sessions/<session_name>

览沃雷达版本
# MID-360S 顶装版。更新后在工作空间根目录重新编译两包，停止旧导航进程后重新启动。
colcon build --packages-select fast_lio fastlio_nav2_localization
source install/setup.bash
# SESSION 换成实车使用的建图目录，先确认文件存在。底盘仍按上文单独启动。
SESSION="$HOME/cleaner/mapping_sessions/2026-12-15_10-29-08"
test -s "$SESSION/red_yellow_removed_map_z3.pcd"
ros2 launch fastlio_nav2_localization mid360_prior_navigation.launch.py \
  session_dir:="$SESSION" prior_mode:=synced

# 一次只运行一份导航。停车并退出导航后，改上面最后一个参数再启动。
# synced（改进版方案二，默认）按 bevplace_relocalization_livox.yaml 的行进/停靠开关触发。
#   仓库默认两项开启，行进只修航向。实车若曾关掉，检查 enable_running_correction、
#   running_correction_mode 和 enable_docking_correction。synced 本身不强制打开这些功能。
# fixed（方案三）首定位后关闭行进和停靠自动纠偏，继续用先验地图匹配每帧雷达。
#   两种模式都可停车后在 RViz 用 2D Pose Estimate 触发附近关键帧检索和 GICP 验证。
#   这个入口启用了 manual_pose_search_enable。切换模式需重启，不能只动态改一个节点。
#
# FAST-LIO 等首个锚点到达且满足 anchor_delay_sec 后，在 map 系建一次冻结的先验树。
# verifier 采纳的 map->odom 通过 /fastlio_nav2/prior_anchor 传递，下一帧按新变换查询。
# 该值不含黄线偏置和对外 TF 的平滑，短时间内可能与 tf2_echo 有差异。
# 两包须使用相同版本。纠偏超时或中止后，verifier 会拒绝到期或已收到取消通知的旧尝试。
# 另一终端检查三个节点的模式应一致。看到 prior_anchor 只能说明 verifier 已采纳，
# 还要在 laser_mapping 日志确认“先验匹配已启用”及点数，读取失败或点数不足会保留自建图。
ros2 param get /laser_mapping prior_map.mode
ros2 param get /bevplace_registration_verifier_node prior_mode
ros2 param get /bevplace_relocalization_node prior_mode
ros2 topic echo /fastlio_nav2/prior_anchor --qos-durability transient_local --once
# 对比时用同一 session、起点、速度、路线，分别记录走廊中段和终点的实测横偏及锚点变化。
# 离线数学和超时策略回归测试（工作空间根目录，需 Eigen3）
# c++ -std=c++17 -I/usr/include/eigen3 tools/test_prior_modes.cpp -o /tmp/test_prior_modes && /tmp/test_prior_modes

# 原长命令也可用。MID-360S 导航自动选择 synced，可追加 prior_mode:=fixed。
# 如需复现原先一次性转到 odom 的行为可加 prior_mode:=legacy，此时地图路径取自 YAML。
# RSAIRY 及直接启动 mid360_mapping.launch.py 的默认模式仍为 legacy。
ros2 launch fastlio_nav2_localization nav2_bevplace_fastlio_odom_launch.py \
  session_dir:=mapping_sessions/2026-12-15_10-29-08 \
  robot_launch:=$HOME/cleaner/install/fastlio_robot_description/share/fastlio_robot_description/launch/mid360_robot_state_publisher_launch.py \
  fastlio_launch:=$HOME/cleaner/install/fast_lio/share/fast_lio/launch/mid360_mapping.launch.py \
  fastlio_config:=$HOME/cleaner/install/fast_lio/share/fast_lio/config/mid360_top_center.yaml \
  odom_bridge_config:=$HOME/cleaner/install/fastlio_nav2_localization/share/fastlio_nav2_localization/config/fastlio_odom_bridge_mid360.yaml \
  config:=$HOME/cleaner/install/fastlio_nav2_localization/share/fastlio_nav2_localization/config/bevplace_relocalization_livox.yaml \
  local_tracking_config:=$HOME/cleaner/install/fastlio_nav2_localization/share/fastlio_nav2_localization/config/teaser_feature_relocalization_livox.yaml \
  start_imu_republish:=false \
  pointcloud_topic:=/cloud_registered_imu \
  source_axes_order:=x,y,z source_axes_signs:=1,1,1 \
  manual_pose_search_enable:=true
# 测试功能「RViz 手动给位置 → 8m 内关键帧搜索 + GICP 验证」：在启动命令末尾加
#   manual_pose_search_enable:=true
# 然后在 RViz 用 2D Pose Estimate 点一个粗位置（±8m 即可）。verifier 不再直接采纳
# /initialpose，而是由 BEVPlace 节点以点击位置为圆心检索附近关键帧，经 small_gicp
# 验证通过后才平滑更新 map->odom；日志见 /fastlio_nav2/bevplace/status 中的
# manual_pose_search start/attempt/accept。半径等参数在 bevplace_relocalization_livox.yaml
# 的 manual_pose_search_*（默认 8m）。不加该参数时保持旧行为（verifier 直接采纳点击位姿）。
# 注意: 别同时开两份 launch / 手动再起一个 bevplace 节点. 同名节点会叠在一起各自
#       加载一遍模型, 内存翻倍, 而且点云订阅被拆散后更容易报「定位点云断流」.
#
#       bevplace 节点的内存构成 (2026-10-31 实测, 用途是判读看门狗告警是否要紧):
#         ~1.58GB 启动基线 = torch+CUDA 上下文 + REIN 模型 + BEVPlace 库
#                           (2585 帧: 描述子 81MB + BEV 图约 100MB) + python/cv2/scipy
#         +20.7MB × local_feat_cache_size  <- 唯一随运行时间涨的一块, 有上限
#         +~10MB 每次检索的临时量 (展开式距离, 已消掉原来 162MB 的临时矩阵)
#       所以「关键帧多的 session 稳态就是 1.7~1.9GB」是正常的, 不是泄漏:
#       2026-10-31 那轮 MemAvailable 全程 3.0~4.3GB、swap 0%, 属于假告警.
#       看门狗的单进程门限已从 1800 抬到 2000 (见 scripts/system_memory_watchdog.py).
#       真要降内存: 调小 local_feat_cache_size (yaml, 默认 8 个 = 166MB).
#
#       重启前确认 DDS 里没有上一轮的孤儿进程 (用 kill -9 杀过 ros2 launch 的话,
#       robot_state_publisher / fastlio_runtime_logger_node 会变成孤儿继续占着
#       participant index, 新 launch 就会有节点报
#       "failed to create domain" 起不来). 一条命令看清谁还挂在 domain 上:
#         ss -uanp | awk '$4 ~ /:7[4-9][0-9][0-9]$/ {print $NF}' | grep -oE '"[^"]*"|pid=[0-9]+'
#       正常只应看到 turn_on_robot. 有别的就按 pid kill -9 掉再启动.

# 启动检查:
#   ros2 topic hz /rslidar_points               # 应 ~10Hz (之前被链路拖成 5~6Hz)
#   ros2 topic echo /Odometry --once            # camera_init->body, 应有 /Odometry
#   ros2 topic echo /fastlio_nav2/odom --once   # odom->base_link
#   ros2 run tf2_ros tf2_echo odom base_link
#   ros2 topic echo /fastlio_nav2/bevplace/verifier/status  # 初始定位 accept 后固定
#   # 驱动自诊断: pub_ms 应从 180ms 降到几毫秒, dropped 应归零
#   grep "rslidar cloud diag" ~/.ros/log/<最新>/launch.log | tail -3
#   # FAST-LIO 自诊断: 不应再出现 STALE_BEHIND_IMU
#   grep -c STALE_BEHIND_IMU ~/.ros/log/<最新>/launch.log

# ----------------------------------------------------------------------------
# DDS 丢包: 点云只到 6~8Hz 而不是 10Hz (2026-10-30 实测)
#   现象: 驱动侧 10Hz 稳定发出 (sent=10/s dropped=0/queue=0), 订阅端只收到 8.4Hz,
#         帧间隔整拍跳 0.2/0.3s —— 是整帧丢, 不是 FAST-LIO 调度不过来
#         (驱动的 ws 回调里 drop_reason 全是 OK, 它自己没丢).
#   根因: 单帧点云 83k 点 ≈ 2.2MB, 在 lo 上被切成 34 个 64KB 分片一口气灌进来;
#         内核 net.core.rmem_max 默认 208KB, 每个订阅 socket 只装得下 2~3 个分片,
#         队列一满就丢分片, 而 BEST_EFFORT 丢一个分片 = 整帧作废.
#         实测各 socket 丢了多少分片 (读 /proc/net/udp 最后一列 drops, 端口用
#         ss -uanp 对进程):
#           local_obstacle 60.5k   fastlio_odom_to 60.1k   fastlio_mapping 59.8k
#           fastlio_runtime 54.7k  keyframe_saver  34.6k
#         发送侧 UdpSndbufErrors 也在涨, 所以发送 socket 的 wmem 一起放开.
#   修法分两步, **顺序不能反**:
#     1) 放开内核上限 (做一次, 重启仍在):
#          printf 'net.core.rmem_max = 33554432\nnet.core.wmem_max = 33554432\n' \
#            | sudo tee /etc/sysctl.d/99-ros2-dds-udp.conf
#          sudo sysctl -p /etc/sysctl.d/99-ros2-dds-udp.conf
#        确认: sysctl net.core.rmem_max  → 33554432
#     2) 再打开 config/cyclonedds_localhost.xml 末尾被注释掉的
#          <Internal><SocketReceiveBufferSize min="16MB"/></Internal>
#        顺序反了会**所有节点都起不来**: CycloneDDS 0.10.5 里 @min 既是申请值
#        也是硬下限, 内核给不到直接判定失败, 报
#        "failed to increase socket receive buffer size to at least 16777216 bytes,
#         current is 425984 bytes" → "rmw_create_node: failed to create domain".
#        2026-10-30 就这么误伤过一次 (standalone 起驱动起不来, 看着像端口冲突).
#   验证 (socket 缓冲在创建时定, 改完必须整份 launch 重启):
#     python3 /tmp/dds_cloud_probe.py 25     # 期望 ~10Hz, >0.15s 间隔应 <2%
#     # 各 socket 的 drops 应停止增长 (30s 内不再变):
#     python3 -c "import sys;[print(f.split()[1],f.split()[12]) for f in open('/proc/net/udp').read().splitlines()[1:]]" | sort -u | head
#
#   两个环境变量已做成**全局默认** (2026-10-30), 不用每次敲:
#     ~/.cleaner_dds.sh 里 export ROS_LOCALHOST_ONLY=1 和 CYCLONEDDS_URI=...(本 xml)
#     ~/.bashrc 和 ~/.profile 各 source 一次 → 交互式终端 + ssh 登录都生效.
#     为什么必须全局: 这套设置要求"所有进程一致", cleaner 的 launch、rviz/rqt/
#     ros2 topic、底盘 turn_on_robot, 少一个就跟别人发现不了 (表现是某节点莫名
#     收不到话题), 所以做成默认比每次手敲可靠.
#     覆盖不到的场景: 非交互式 shell (sudo / systemd / cron / ssh host 'cmd'),
#     这些要在脚本里显式 `. ~/.cleaner_dds.sh`.
#     临时关掉 (笔记本远程看话题): unset CYCLONEDDS_URI; export ROS_LOCALHOST_ONLY=0
#     坑: 若哪天 sysctl 没生效 (换机器/重装), CYCLONEDDS_URI 里那段 16MB 硬下限
#         会让**所有**节点起不来 —— 见上面"顺序不能反".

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
# 生成路径两种方式: 遥控录制 (3.1) / RViz 地图点选 (3.2), 然后回放 (3.3).
# 所有节点都在 cleaner 工作空间内, 完全自包含, 不依赖 scrubber_ws.
# 录制阶段自动检测 /cmd_vel 上的人工控制 (keyboard / joystick),
# 路径**原样录在 odom 原坐标里存盘**, 录制端不做任何对齐/去偏移
# (定位的 map→odom 修正一概不进轨迹, 所以路径上不会有折返尖角);
# 回放阶段由 path_loader 按当前定位把整条路径一次性搬到 map, 再用 path_follower 跟踪.

source ~/cleaner/install/setup.bash

# ----------------------------------------------------------------------------
# 3.1 录制路径 (path_recorder)
# ----------------------------------------------------------------------------
# 方式1: 自动模式 (默认), 监控 /cmd_vel, 检测到人为控制自动开始
ros2 launch fastlio_nav2_localization path_recorder_launch.py \
  output_dir:=/home/yu/cleaner/mapping_sessions \
  odom_frame:=odom


# 方式2: 纯手动模式, 通过服务控制
ros2 launch fastlio_nav2_localization path_recorder_launch.py auto_record:=false

# 录制过程:
#   - 启动 path_recorder
#   - 用键盘遥控机器人走一遍你想记录的路径
#   - 结束必须手动调 finish (没有时间阈值/自动保存; finish 前可以 pause)
#   → 保存到 mapping_sessions/<session_name>/recorded_path_<timestamp>.yaml

# 录的是什么 (2026-11-02 改):
#   只采 odom→base_link 的连续轨迹, YAML 里 global_frame 写 odom, 不做任何对齐/平滑.
#   刻意去掉了: odom→map 对齐锚点 / 定位跳变门 / 原地转向折叠 — 这些都在回放端做.
#
#   存盘前只做「抽稀」(path_geometry.hpp, 只丢点、不改点):
#     - 每隔 path_point_spacing (默认 5m) 留一个路径点;
#     - **原地转向点整段保留**: 位置几乎不动、朝向转 >inplace_keep_yaw_deg (30°) 的那一段,
#       保留入弯点和出弯点 —— 丢了它就不知道回放时要在那里原地转;
#     - 拐点保护: 偏离首尾弦 >path_corner_tol (0.15m) 的极值点也保留, 直路的弯不被弦切掉.
#   所以存下来是「直线段每 5m 一点 + 原地转向点 + 拐点」, 位置/朝向与录制时完全一致.
#
# 录制方式的要求:
#   硬要求 1: odom→base_link 必须连续 (定位节点在跑), 录制中途别重启底盘/定位.
#             本栈里 odom 由 fastlio_odom_to_base_node 发, turn_on_robot 用 publish_tf:=false.
#   硬要求 2: 原地转向要「停住转到头再走」, 位置别边转边溜太远 (>inplace_keep_dist 0.30m),
#             否则那一段会被当成普通路段抽稀掉, 回放就不在原地转了.
#   软要求  : 直行段稳住方向; 转弯一次转完再走 (边走边转的弧线回放时只能按点原地转).

# 结束后的关键日志:
#   📐 路径抽稀: N → M 点 (每≤5.0m 一点, 原地转向段保留), ... odom 原生坐标 (未对齐)

# ----------------------------------------------------------------------------
# 3.1.1 途中记临时停靠点 + 顺带做一次 BEVPlace 局部纠偏
# ----------------------------------------------------------------------------
ros2 launch fastlio_nav2_localization teach_record_launch.py odom_frame:=map
# 用 teach_record_launch.py 一键起最省事 (它同时起 path_recorder + waypoint_docking, 不起 follower);
# 只想单独起停靠点节点时:
source ~/cleaner/install/setup.bash
ros2 run fastlio_nav2_localization waypoint_docking_node --ros-args \
  -p robot_frame:=base_link -p global_frame:=map \
  -p output_dir:=/home/yu/cleaner/mapping_sessions
# (别用 waypoint_docking_launch.py, 那个会把 path_follower 也拉起来, 录制时不需要)

# 开到停靠位置后的固定顺序 (顺序很重要):
#   1) 停车停稳, 等 1~2s   ← 纠偏要求静止, 要先攒够静止帧
#   2) 触发一次 BEVPlace 局部纠偏 (关键词「停靠中」命中 docking_correction 机制)
ros2 topic pub --once /waypoint_docking/status std_msgs/msg/String "{data: '停靠中 #record'}"
#   3) 等纠偏结束 (最多 25s), 看状态:
ros2 topic echo /fastlio_nav2/bevplace/status          # 成功: docking_correction accept N/4
ros2 topic echo /fastlio_nav2/bevplace/verifier/status
#   4) 纠偏完再记点 (先记后纠, 存下的坐标就带着旧偏差)
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger "{}"

# 其它停靠点服务:
ros2 service call /waypoint_docking/list        std_srvs/srv/Trigger "{}"  # 看已记的点 (JSON)
ros2 service call /waypoint_docking/remove_last std_srvs/srv/Trigger "{}"  # 撤掉上一个
ros2 service call /waypoint_docking/clear       std_srvs/srv/Trigger "{}"  # 清空 (仅 IDLE/FINISHED)
ros2 service call /waypoint_docking/save        std_srvs/srv/Trigger "{}"  # 存 dock_points_<ts>.yaml

# 纠偏的边界 (bevplace_relocalization.yaml):
#   radius=10m 只在「odom 推算的当前位置」周围检索, 不回退全局; timeout=25s, 最多 4 次, 每 4s 一次;
#   必须之前定位成功过 (has_localized_once), 否则状态打 skip 并交给全局检索;
#   结果还要过 verifier 的 small_gicp + 跳变门 + 一致性门才改 map->odom (不会硬跳).
#   回放时不用手动发: waypoint_docking 到站会自己发「停靠中 #N」.

# 服务控制 (所有模式通用):
ros2 service call /path_recorder/start     std_srvs/srv/Trigger "{}"   # 手动开始
ros2 service call /path_recorder/pause     std_srvs/srv/Trigger "{}"   # 暂停/继续
ros2 service call /path_recorder/finish    std_srvs/srv/Trigger "{}"   # 结束保存
ros2 service call /path_recorder/clear     std_srvs/srv/Trigger "{}"   # 清除
ros2 service call /path_recorder/get_path  std_srvs/srv/Trigger "{}"   # 查看路径 JSON

# 可视化:
#   RViz → Add → By Topic → /path_recorder/track (录制中实时轨迹)
#   RViz → Add → By Topic → /path_recorder/saved_path (最终抽稀后的路径)

# ----------------------------------------------------------------------------
# 3.1.2 多条路径拼成一条 (path_joiner_node) (NEW 2026.11)
# ----------------------------------------------------------------------------
# 把按顺序录的几段路径接成一条完整路径, 接缝处只做一次刚体变换, 每段内部形状不变.
# 输出是 path_recorder 同格式的 YAML, path_loader / waypoint_docking 直接能读.

ros2 run fastlio_nav2_localization path_joiner_node.py \
  recorded_path_A.yaml recorded_path_B.yaml recorded_path_C.yaml \
  --dock dock_A.yaml --dock dock_B.yaml --dock dock_C.yaml \
  -o joined_path.yaml \
  --dock-out joined_dock_points.yaml

# 拼接方式 --mode (默认 auto):
#   auto      全是 map 坐标 → none; 含 odom → chained (odom 是每次开机新建的世界帧,
#             两个 odom 文件同名不等于同一坐标系)
#   none      坐标原样接上。同一次 FAST-LIO 运行里录的几段 odom 用这个才保留真实相对位置
#   translate 只平移: 后一段的起点平移到前一段的终点, 朝向不变 (车被搬过位置的场景)
#   chained   位姿对齐: 后一段起点的 (x,y,yaw) 贴到前一段终点 → 位置和朝向都连续

# 例子: 两次开机分别录的 odom 路径, 想接着走
ros2 run fastlio_nav2_localization path_joiner_node.py a.yaml b.yaml --mode chained

# 注意:
#   - 输出 global_frame 取第一个文件的; 各段坐标系不一致时 auto 会走 chained 并打日志.
#   - 接缝处两点重合 (<min_point_gap 0.05m) 会去掉重复点; 时间戳按段接续.
#   - 节点启动即拼接一次, 之后常驻: ~/joined_path (latched, RViz 可看),
#     服务 ~/join 可按当前参数重跑 (改过源文件后不用重启).
#   - 拼接只保证接缝连续, 不保证几何正确: chained/translate 是"假定接着走"的假设,
#     要用 RViz 看一眼接缝, 或者回放前先用 path_loader 的 publish_only 检查.

# ----------------------------------------------------------------------------
# 3.2 在地图上画路径 (map_path_editor) (NEW 2026.10)
# ----------------------------------------------------------------------------
# 不用开车录制: 直接在 RViz 的地图上按顺序点出路线, 存成 path_recorder 同格式的
# recorded_path YAML; 同时把任意几个顶点标成停靠点, 存成 waypoint_docking 同格式的
# dock_points YAML. 两个文件都能被 3.3 / 3.5 的回放链直接加载.
# 编辑器只订阅 /clicked_point, 不查 TF: 定位和底盘都不必启动, 只要能显示 map 即可.

source ~/cleaner/install/setup.bash
ros2 launch fastlio_nav2_localization map_path_editor_launch.py
# 可选参数:
#   session_name:=<session>    存到指定 session (默认 = 最新的 session 目录)
#   path_file:=...             载入已有 recorded_path, 直接在上面挑停靠点 (不用重画)
#   dock_indices:="3,7,12"     载入后按索引直接标成停靠点
#   dock_stay_sec:=30          新标停靠点的停留时长 (s)
#   min_point_distance:=0.10   两次点击的最小间距 (m), 防手抖重复点

# RViz 一次性配置:
#   - Fixed Frame 设为 map
#   - 工具栏 "+" → 添加工具 Publish Point (点一下 = 加一个路径顶点)
#   - Add → By Topic → /map_path_editor/markers (MarkerArray)
# 显示: 绿线=路径, 蓝点=顶点, 白字=索引号, 黄球+箭头=当前光标(箭头即该点朝向),
#       红球=停靠点, 标签 D4 表示"路径点 #4 是停靠点".
# 朝向自动取"指向下一个点"的切向, 末点沿用最后一段, 不用手填.

# 画路径: 用 Publish Point 沿路线顺序点, 每点一下加一个顶点.
# 点错了撤销最后一个, 或整个清空:
ros2 service call /map_path_editor/undo   std_srvs/srv/Trigger "{}"
ros2 service call /map_path_editor/clear  std_srvs/srv/Trigger "{}"
ros2 service call /map_path_editor/status std_srvs/srv/Trigger "{}"   # 点数/停靠点/总长

# 原地转向的直角弯怎么点 —— 只要 3 个点, 打转交给 path_follower:
#         C  ← 出弯后 ≥1.5m 处再点一下 (落在出弯直线上)
#         │
#         B  ← 拐角点 (车要打转的位置)
#        ╱
#       A    ← 进弯直线上, 离拐角 2~3m
#   A→B→C: B 的朝向会自动变成 B→C 方向, 正好是原地转向的目标朝向.
#   C 必须够远 (≥1.5m): 出弯朝向用"B 之后 1.0m"那段量出来, 太近会退化、转向方向偏.

# 挑停靠点 (两种方式, 可混用):
ros2 launch fastlio_nav2_localization map_path_editor_launch.py \
  path_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
  dock_indices:="3,7,12"

ros2 service call /map_path_editor/save std_srvs/srv/Trigger "{}"

#   a) 停靠模式: 打开后每点一下既加路径点又标成停靠点, 点完关掉
ros2 service call /map_path_editor/dock_mode std_srvs/srv/SetBool "{data: true}"
ros2 service call /map_path_editor/dock_mode std_srvs/srv/SetBool "{data: false}"
#   b) 挑已有点: next/prev 把光标移到目标点(黄球), mark_dock 切换该点的停靠标记
ros2 service call /map_path_editor/next      std_srvs/srv/Trigger "{}"
ros2 service call /map_path_editor/prev      std_srvs/srv/Trigger "{}"
ros2 service call /map_path_editor/mark_dock std_srvs/srv/Trigger "{}"

# 存盘 (至少 2 点):
ros2 service call /map_path_editor/save std_srvs/srv/Trigger "{}"
# → mapping_sessions/<session>/recorded_path_<ts>.yaml   路线 (3.4 格式)
# → mapping_sessions/<session>/dock_points_<ts>.yaml     停靠点, 带 route_file 指回路线
#   没标停靠点就只生成路线文件; 停靠点按路径索引排序写, 回放时自然按路线顺序停.

# 回放:
ros2 launch fastlio_nav2_localization path_replay_launch.py \
  path_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml
# 带停靠点 (dock_points 里已有 route_file, 只给 points_file 也会自动带上路线):
ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
  route_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
  points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml

# 画多密 / 画在哪 (2026.10 起 path_follower 默认 turn_mode=in_place):
#   - 直段: 点间距 ≥0.5m (再近不影响跟踪 —— 回放端按 min_wp_span=0.5 自动往后跳到
#     ≥0.5m 的点当目标, 只是画出来密);
#     到点后若下一段与车头夹角 ≤3°(in_place_skip_deg) 就不停车, 所以缓弯多撒几个点
#     就行, 不必每点都停.
#   - 真拐角: 按上面 A/B/C 点. 车开到 B 的 0.15m 到达圈内停下 → 原地转到朝 C → 走 C.
#   - 原地转外廓: 车 0.74×0.40m, 绕中心转 90° 扫过半径 ≈0.42m (直径 0.84m),
#     打转点四周留 0.45~0.5m 净空; 走廊 <0.9m 别画尖角, 在弯里多点几个点画成弧线.
#   - 停靠点放在出弯后 ≥1m 的直段上, 别放拐角顶点: 到点判据带 ±10°
#     (arrive_yaw_tolerance) 朝向容差, 放拐角上容易在转向过程中误判到达.
#   - 想恢复老的"边走边转 + 大拐角停转": 回放时加 turn_mode:=arc (才会用到 corner_rotate_*).
#
# 已知遗留(2026-10-28 记录, 未改): 原地转的松手判据 in_place_align_tol=0.7° 只是说
#   「差这么多也算转完」, 而直行段 ω≡0 不修航向 —— 0.7° 跑 16m 就是 in_place_max_cte 的
#   0.2m. 实测每段起步残差 0.34/0.62/0.79/1.00/0.58°, 段长 10~30m, 所以几乎每段都会
#   「直行偏离 -0.200m, 停车重瞄」, cte 呈锯齿. 试过在 SETTLE 里「收尾补转」(重新量 θe,
#   超 0.2° 就回 ROTATE 补一下), 2026-10-29 已撤回: 开环小角度是一跳一跳的, 落点不可控.

# ----------------------------------------------------------------------------
# 3.3 回放路径 (path_replay)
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
# 3.4 YAML 路径格式
# ----------------------------------------------------------------------------
# recorded_path_<ts>.yaml 格式:
#   /* path_recorder */:
#     ros__parameters:
#       global_frame: "odom"        ← 2026-11-02 起是 odom 原坐标 (老文件是 map)
#       robot_frame: "base_link"
#       recorded_path:
#         - [x, y, yaw, timestamp_sec]  ← 每行一个位姿
#         - [1.234, 5.678, 0.523, 1755000000.123]
#         ...
#   点数: 直线段每 <=5m 一点, 原地转向点(入/出弯)和拐点额外保留 (见 3.1).
#
# 回放怎么把 odom 坐标的路径放到 map 下 (path_loader / waypoint_docking 都支持):
#   align_mode:=robot_start (默认)  T = pose(map←车现在) ∘ inverse(pose(odom←车现在))
#                                   → 路径起点对到车当前位姿, 整条路径刚体搬过去.
#                                   跨次开机也能用 (odom 是每次开机新建的世界帧).
#   align_mode:=map_odom            直接套当前 TF 的 map→odom. 只在「录和放是同一次
#                                   FAST-LIO 运行」时才对, 跨次开机整体错位.
#   align_mode:=none                原样坐标, 不搬.
#   global_frame: "map" 的老文件会被识别为"已在 map 下", 自动跳过.

# ----------------------------------------------------------------------------
# 3.5 多点临时停靠点 (waypoint_docking) (NEW 2026.08)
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

# 方式2: 手动编辑 YAML (见 3.6 格式), 然后加载:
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
# 3.5.1 停靠点触发 BEVPlace 局部纠偏 (2026-10-30)
# ----------------------------------------------------------------------------
# 目的: 长时间跟踪后 map->odom 会攒下几厘米到几十厘米漂移, 下一段路径就带着它走。
#       在临时停靠点停稳那一刻顺手校一次, 每段路径都从干净位姿出发。
#
# 做法: **不是全局定位**, 只在「当前 odom 推算出的 map 位置」周围 10m 内检索关键帧:
#       waypoint_docking 到站发一次「停靠中 #N」
#         → BEVPlace 节点(平时休眠)被唤醒, 重新订阅点云
#         → 停稳后攒 15 帧(~1.5s) → BEVPlace 推理 → 只在 10m 圈内 top-K → RANSAC 候选
#         → 仍要过 verifier 的 small_gicp + 重叠度 + 跳变门 + 一致性门
#         → 采纳后 verifier 按 3s 平滑曲线改 map->odom(不会硬跳), 纠偏节点重新休眠
#       超时(65s)/尝试次数用完(5次)/车又开走 → 收工, map->odom 保持原样。
#       全程不做全局检索(local fallback 默认关闭), 所以不会跳到相似的另一条走廊。
#
# 参数 (config/bevplace_relocalization.yaml 的 docking_correction_* 一段):
#   docking_correction_radius_m          10.0   检索半径(用户要求的方圆 10m)
#   docking_correction_timeout_sec       65.0   一次纠偏总时限 (2026-12-02 由 55 加 10s)
#   docking_correction_max_attempts      5       (由 4 加 1 次，给一致性第 3 票留机会)
#   docking_correction_retry_period_sec  3.0
#   停靠停留 default_stay_sec 30→10s；编排器等纠偏 correction_wait_timeout_sec 60→70s
#   （须大于 65s，保证纠偏先收工）。#2 失败原因：4 次用完时一致性只有 2/3，不是匹配差。
#   2026-12-02：普通到达（d<arrive_tolerance 0.4m）也必须 settled 才进停靠，
#   避免到站时还在 0.2~0.3m/s 溜车，纠偏刚起步就被 abort_moving（#6 实测）。
#   settled = arrive_settle_sec(默认2s) 内位置变化<0.05m、朝向<3°；嫌慢可调到 0.5s。
#   2026-12-02：停靠/行进中纠偏严格分开——每轮 attempt 锁存模式（running/docking），
#   停靠只认自己发起的 docking full attempt；running 的迟到 accept（yaw_only）打
#   ignored_foreign_accept，不再计入停靠成功；start_docking 会作废在飞 running attempt。
#   2026-12-02：verifier 的 consistency_reset_odom_moved 也计票——清窗后把本次结果作为
#   新窗口第 1 票并发布锚点（旧实现跳过计票）。#6 之前 reset(1.884m) 白丢一票 + stale
#   废一票 + 5 次用完=2/3；改后 reset=1/3、后续 2/3、3/3 可提前定稿。
#   2026-12-02：large_correction_gate_jump_m 0.3→0.6m——0.3~0.6m 的停靠纠偏不再要求
#   fit≤0.8/ov≥0.6，交给通用 fitness/overlap/跳变/一致性门；≥0.6m 仍走品质门。
#   docking_correction_fallback_to_global false  为空时回退全局 = 把停靠保障打穿, 别开
#   docking_correction_require_stationary true   车没停稳不发起
#
# 观察:
#   ros2 topic echo /fastlio_nav2/bevplace/status
#     docking_correction start / odom_local_search ... correction=true /
#     docking_correction accept | end reason=timeout|max_attempts|abort_moving
#   ros2 topic echo /fastlio_nav2/bevplace/verifier/status   # 采纳/拒绝的具体数值
#
# 手动触发(不用真到站, 调试用):
#   ros2 topic pub --once /waypoint_docking/status std_msgs/String "{data: '停靠中 #99'}"
#
# 前提与坑:
#   - 停靠时长要留够: default_stay_sec=30s 刚好; 调到 <10s 会来不及走完一轮, 要么改大
#     停靠时长, 要么接受「来不及就放弃纠偏」(放弃是安全的, map->odom 不动)。
#   - 纠偏能采纳的最大幅度受 verifier 的 max_map_odom_jump_m(2026-10-30 起 2.0m,
#     原 1.0m)/ max_map_odom_jump_yaw_deg(50°) 限制。放宽到 2m 是因为模式F 下
#     map->odom 建好后不再修正, FAST-LIO 的长距离漂移就是这个「真实位置 vs odom
#     推定位置」的固定偏差, 门限 1m 会把超过 1m 的漂移判成跳变而永远修不动。
#     代价: GICP 沿走廊滑走 ~1.2m 的坏结果现在也能过这道门, 防错定位只剩
#     一致性门 + 重叠度 + fitness —— 所以停靠纠偏必须保持「10m 圈内 + 不回退全局」。
#     实测漂移超过 2m 时, 先查清漂移来源, 再考虑继续放宽。
#   - 每次停靠只触发一次(状态话题是边沿事件); 需要再来一次就重发上面那条 pub。
#   - 纠偏期间 BEVPlace 节点是醒着的(约占 1 个 CPU 核跑 torch+RANSAC), 收工即休眠。

# ----------------------------------------------------------------------------
# 3.6 停靠点 YAML 格式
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
# 3.7 完整启动命令 (从零到执行)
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
# 5.1 odom 和物理不符 —— 完整排查流程 (2026-10-29)
# ============================================================================
#
# 症状：肉眼看小车慢慢往左偏，/odom 却把 cte 算成往右 -0.200m 触发「停车重瞄」；
#       或者起步肉眼没偏，odom 说偏了 1°。
#
# 为什么要走这套流程：/odom 的 yaw 100% 来自左右轮反馈 wz=(vL-vR)/0.48，没有第二个
# 源交叉验证；而 imu_republish 的 enable_motion_gate 在 |cmd_wz|<0.03 时把陀螺 z 清零
# —— 直行、起步这些「最需要看偏没偏」的时刻，唯一的物理角速度传感器是关着的。
# 所以同一个现象既可能是真转向，也可能是伪差速，必须先分清再改。
#
# 三类原因，改法完全不同：
#   A 数据通路  单轮反馈跳变 / 两轮时间戳错位 / 过期反馈  -> 改 serial_connect
#   B 标定      轮距 0.48 / 轮径(erpm→m/s 的 8553) / 每轮 scale -> 改参数
#   C 打滑      轮子转得比车实际滚动快(载荷/地面)          -> 编码器无解，必须上陀螺
#
# ---- 步骤 0: 前置 ----
ros2 node list | sort | uniq -d                 # 不能有重复节点(双份 /odom 会互相打架)
journalctl -k -n 200 | grep -i "killed process" # 有名 OOM 先处理(内核会杀 rslidar 驱动)
ros2 topic echo --once /fastlio_nav2/bevplace/local_tracking/status  # 别停在 stale_odom_tag
#
# ---- 步骤 1: 关运动门控(不关后面测到的全是 0) ----
# 改 src/fastlio_nav2_localization/config/imu_republish.yaml: enable_motion_gate: false
# 然后重启 imu_republish 节点。该参数在 __init__ 里只读一次，ros2 param set 无效。
# 验证: 手把车往左(俯视逆时针)拧, angular_velocity.z 应为正; 静止时 ≈0
ros2 topic echo /imu/data --field angular_velocity.z
#
# ---- 步骤 2: 静置零偏 ----
python3 src/fastlio_nav2_localization/scripts/gyro_bias_sampler.py --duration 60
# 判据 |均值| <= 0.002 rad/s (0.11°/s)。超了就把值填回 gyro_bias_z 重启再测。
#
# ---- 步骤 3: 原地转标定(校轮距 track=0.48 / IMU scale) ----
python3 src/fastlio_nav2_localization/scripts/yaw_turn_calibration.py
# 另一人盯地面记号, 原地左转整 360°, Ctrl-C 看三行累计转角
# 判据: 轮速 yaw 与陀螺 yaw 相差 <= 2% (360° 上就是 7°)
#
# ---- 步骤 4: 直线里程(校轮径 / 8553 除数) ----
# 地上量出整 10m, 开直线, 同上脚本读「轮速 路径/位移」
# 判据: ±0.3% (10m 上 3cm)
#
# ---- 步骤 5: 分段对比(核心 —— 直接判 A/B/C) ----
python3 src/fastlio_nav2_localization/scripts/odom_gyro_segment.py --csv /tmp/odom_seg.csv
# 动作顺序: 静止 10s -> 原地左转 90° -> 右转 90° -> 直线起步走 3m 停 3s (重复 5 次)
#           -> 直线不停走 30~50m。每收一段打一行, Ctrl-C 出总表。
# 判据表:
#   30~50m 直行段 |轮速yaw - 陀螺yaw| <= 0.3°       -> 轮速可信, 偏属 B 类(标定/机械)
#   只在起步 1.2s 内差 1~2°, 之后不再增长          -> C 类打滑(伪差速)
#   差值随里程线性增长                             -> B 类, 轮距或轮径错
#   陀螺明显大于轮速                               -> 轮速漏检(轮径偏小/反馈被丢)
#   全程恒为 0 且提示 motion_gate                 -> 步骤 1 没生效
#
# ---- 步骤 6: 底盘 CSV 交叉验证(不测车也能做, 翻上一趟日志即可) ----
# turn_on_robot 的 CSV 里查这几列:
#   left/right_feedback_age_sec 都 < 0.02, 且两轮 |差| < 0.005   -> 时间戳不错位
#   fb_stale_left/right 全 0                                      -> 没有过期反馈
#   target_*_duty 两轮相同时 actual_*_erpm 差 > 2%                 -> 真差速(轮子/载荷)
#   单轮单拍跳变 > 400erpm 且另一轮没有对应跳变                    -> A 类数据通路
# (2026-10-28 那趟实测: age 0.2~2.4ms, 左右 age 差 <=14ms, 无 stale -> 判 A 类排除,
#  但 14ms 错位在 0.3m/s 时对应 ~2 erpm 的量级, 解释不了 4.5% 的起步差)
#
# ---- 步骤 7: 收尾 ----
# 把 imu_republish.yaml 的 enable_motion_gate 改回 true 并重启(门控一直关着的话,
# EKF 会吃进陀螺真实噪声和残余零偏)。备份 /tmp/odom_seg.csv 与对应的底盘 CSV。
#
# ---- 结论落到改法 ----
# B 类 -> 标定: 每轮 Odom_Scale / 轮径 / 轮距, 用步骤 3、4 的结果按比例改
# C 类 -> 让 EKF(或 path_follower)拿到未门控的陀螺 vyaw:
#         imu_republish 加一档「输出两路」: /imu/data(门控, 给别处) + /imu/raw_yaw_rate(不门控)
#         robot_localization_ekf.yaml 的 imu0 改用后者
# A 类 -> serial_connect 里给反馈做时间戳外推 / 成对校验后再更新 odom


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
#   auto_record: true           自动检测 /cmd_vel 开始录制
#   record_rate: 10.0           采样频率 (Hz)
#   min_point_distance: 0.05    最小采样距离 (m)
#   path_point_spacing: 5.0     存盘抽稀: 直线段每 <=5m 一个路径点 (m)
#   path_corner_tol: 0.15       拐点保护: 偏离首尾弦超过它的点也保留 (m)
#   inplace_keep_dist: 0.30     原地转向判定: 段内点到段首最大位移 (m)
#   inplace_keep_yaw_deg: 30.0  原地转向判定: 段内累计转角下限 (deg), 整段保留入/出弯点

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
#   map_path_editor_launch.py                      ← ★ RViz 地图点选画路径 + 挑停靠点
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
# 途中每个停靠位置（顺序：停稳 → 触发局部纠偏 → 等 accept → 再记点）：
ros2 topic pub --once /waypoint_docking/status std_msgs/msg/String "{data: '停靠中 #record'}"
ros2 topic echo /fastlio_nav2/bevplace/status     # 等到 docking_correction accept
ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger

# 走完手动结束路线：
ros2 service call /path_recorder/finish std_srvs/srv/Trigger

# 停靠点保存：
ros2 service call /waypoint_docking/save std_srvs/srv/Trigger


路径不做几何去抖动（2026-11-02 去掉 path_smooth_* 的滑动平均）：
录制端的抽稀只丢点不改点（每 ≤5m 一个点 + 原地转向点整段保留 + 拐点保护，见 3.1）；
回放端只做两件事，也都不改几何形状——
path_merge_inplace_enabled（默认 true）：把「原地打转」那串密集点（位置累计移动 <inplace_merge_dist 0.30m、朝向累计转 >inplace_merge_deg 30°）折成一个角点，位置取段首、朝向取出弯方向。
min_wp_span（默认 0.50 m）：到达一个 waypoint 后，往后跳到离车 ≥ 这个距离的点才当下一目标；只影响瞄哪个点，不删点。
corner_rotate_deg（默认 30°）：turn_mode=arc 时，前方转角超过它就停下原地转向。

ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
  route_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
  points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml \
  controller_type:=rpp \
  max_speed:=0.25 \
  max_angular_speed:=0.4 \
  corner_rotate_enabled:=true \
  corner_rotate_deg:=30.0 \
  corner_rotate_lookahead:=0.4 \
  corner_rotate_align_tol:=5.0 \

黄线排斥介入（默认关，按需开启）：
  waypoint_docking_launch.py 新增 enable_yellow_line_avoid 开关。开启后链路变为
      path_follower → /cmd_vel_raw → yellow_line_avoid → /cmd_vel → 底盘
  底盘 launch 完全不用改；关闭时与老链路一致。
  - 前提：相机驱动已在运行（orbbec_camera astra.launch.py）。相机不在线时识别无输出，
    排斥自动失效（安全降级），路径跟踪照常。
  - 线在左边 → 叠加负角速度（右转远离）；线在右边 → 正角速度（左转远离）。
  - 调参：yellow_line_k_offset（增益）/ yellow_line_max_bias_angular（上限，示例用 0.06：慢转不甩头）/
    yellow_line_offset_deadband（居中死区）；相机镜像或倒装用 yellow_line_invert_steer:=true。
  - 2026-11-28 修复「看到线却不纠」（先只关冷却，其他保持原样，单变量试）：
      选线近场优先（可见段 y_bottom ≥ yellow_line_near_row_frac 0.85 才参与，远段碎片不推）；
      **唯一的行为改动：去掉 10° 的“整段冷却”** —— yellow_line_max_turn_deg_per_episode 0 = 关闭
      （自然停车条件 = 线离开触发带 |lat| < yellow_line_lat_max_m 0.55 或线消失）；
      触发带 0.35/0.55 不变、max_bias 0.06（慢转）不变、跨骑判据不变、不做输出方向干预；
      其余参数照旧。
  - 调试图：yellow_line_publish_debug:=true，然后看 /yellow_line_detector/debug_image。
  - 介入记录：默认写 地图文件夹/导航log/yellow_line_avoid_<时间>.csv（10Hz），
    列 active/gate/line_detected/line_age/offset_norm/bias_wz/in_wz/out_wz；
    关掉用 yellow_line_log_enabled:=false。active=1 才是真的加了偏置。
    nav_follow 日志里的 wz 是 path_follower 原始指令（加偏置之前），不能用来判断是否介入。
  - 直线段门控（默认开）：yellow_line_straight_only:=true 时启动
    route_segment_gate_node，读同一个 route_file，自动识别 >min_straight_len_m(默认50m)
    的长直线段。joined.yaml 上正好 7 段：93/92/93/94/91/83/68m，前 6 段是清扫行，
    第 7 段是最后回程（x≈5, y -87→-19），不触发。
    yellow_line_active_segments 默认 "1,2,3,4,5,6"；转弯、换道连接、第 7 段都关闭。
    yellow_line_max_lateral_error_m 默认 2.5m（12-01 由 1.5 放宽）：超过它门控判 off-route
    并关闭黄线避让；避让本身会把车推开 1.5m 量级，1.5m 会形成「越躲越关门」的死锁。
    门控话题 /yellow_line_segment_gate/{active,segment,status}；
    TF 缺失/偏出路径/门控节点挂掉 → active=false，0.5s 后停止偏置（安全降级）。
    不要门控就设 yellow_line_straight_only:=false（只要 path_follower 在跟踪就启用）。
  - 航向补偿按段配置：yellow_line_angle_hold_ratio 默认 0.5（其余 5 条直道只回一半），
    yellow_line_angle_hold_ratio_overrides 默认 "3=1.0"（第 3 直道完全不恢复；用 = 而非 :，因为冒号会被 YAML 当六十进制数解析成 181.0 导致节点崩溃），
    segment_topic 默认 /yellow_line_segment_gate/segment。避让 episode 开始时锁存段号，
    之后门控关闭不会改变本次弛豫的选择；ratio=1.0 的段 angle_decay_* 失效。
  - 动态横移冻结 B（12-01 定稿）：定位内部估计保持真实，verifier 只冻结“发布出去”的
    map->odom 横向分量。门控发布当前直段左法向 /yellow_line_segment_gate/normal
    [nx,ny,segment]；verifier 用原始 map->base 在法向上的投影测量横移：
    active 上升沿冻结原始位置，active 期间 lat=(raw_pos-frozen_pos)·n，
    offset=-lat·n 持续加到发布的 map->odom 上；active 结束后继续扣、不回读；
    offset 跨直道保持，**永远不把 offset 放回定位**。
    只有完整定位修正被接受（临时停靠纠偏 accept / 手动初值）时，说明修正后的位姿已准确，
    之前的 offset 直接丢弃、改用修正后的定位；下一次避让重新冻结累加。
    下游 path_follower/门控/原地转向到达/停靠纠偏/RViz 全部使用修正后的 TF。
    参数：bevplace_relocalization.yaml 的 yellow_lat_freeze_enable(默认 true) /
    yellow_lat_normal_topic / yellow_lat_max_m(4.0)。
    path_follower 横向补偿关闭（avoid_comp_lateral_enable=false），只保留航向 comp_h；
    内部实测 Δcte offset 作为 fallback 默认关闭；固定 yellow_offset_* 也默认关闭。
  - 上游静默时排斥节点不发 /cmd_vel，键盘遥控不会被抢；开关关闭时链路与以前完全一致。
  示例：
ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
  route_file:=mapping_sessions/2026-11-04_09-56-46_leveled/joined.yaml \
  points_file:=mapping_sessions/2026-11-04_09-56-46_leveled/joined_dock_points.yaml \
  controller_type:=rpp \
  max_speed:=0.30 \
  max_angular_speed:=0.4 \
  enable_yellow_line_avoid:=true \
  yellow_line_k_offset:=0.4 \
  yellow_line_max_bias_angular:=0.06

ros2 service call /waypoint_docking/start std_srvs/srv/Trigger
ros2 service call /waypoint_docking/pause std_srvs/srv/Trigger "{}"
ros2 service call /waypoint_docking/resume std_srvs/srv/Trigger "{}"

python3 src/fastlio_nav2_localization/scripts/yaw_turn_calibration.py

cd ~/cleaner
python3 src/fastlio_nav2_localization/scripts/clean_recorded_path.py \
  mapping_sessions/2026-09-23_15-37-25/recorded_path_2026-09-28_16-08-43.yaml

ros2 run fastlio_nav2_localization path_joiner_node.py
# 路径和停靠点一起拼：每段的停靠点会被施加与该段路径完全相同的刚体变换
ros2 service call /path_joiner/join_to fastlio_nav2_localization/srv/JoinPaths \
  "{path_files: ['a.yaml','b.yaml'],
    dock_points_files: ['a_dock.yaml','b_dock.yaml'],
    output_file: 'joined.yaml',
    dock_points_output: 'joined_dock_points.yaml'}"

grep "bevplace_verifier drift" ~/.ros/log/bevplace_registration_verifier_node_*.log | tail -6

ros2 service call /yellow_line_detector/save_sample std_srvs/srv/Trigger

ros2 launch orbbec_camera astra.launch.py depth_registration:=true


