# fastlio_nav2_bringup

该包是 FAST-LIO + BEVPlace 定位链路的 Nav2 集成入口，负责：

- 加载 session 中的 Nav2 静态栅格图；
- 启动 Nav2 planner、controller、behavior 和 BT navigator；
- 启动导航 RViz；
- 一键包含 `fastlio_nav2_localization` 的传感器、里程计桥接和 BEVPlace 定位链路。
- 默认记录 Nav2 action、速度、TF 时效性和关键错误，便于复现导航中途停止问题。
- 使用支持旋转进展的 `PoseProgressChecker`，避免低速原地转向被误判为卡死；
- 使用包内行为树保持 `FollowPath` 连续运行；新 Goal 抢占由 Nav2 action/BT navigator 处理，
  避免正常的 1 Hz 重规划触发额外控制器取消。

定位包继续独占 TF 发布：

```text
map --局部跟踪节点--> odom --FAST-LIO odom 桥接--> base_link
```

本包不启动 AMCL，也不发布上述动态 TF。

## 构建

```bash
cd /home/lwm/clean_fastlio2
colcon build --packages-select fastlio_nav2_bringup
source install/setup.bash
```

## 推荐启动

```bash
SESSION=mapping_sessions/2026-07-18_14-39-09
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=$SESSION
```

该入口会关闭原 `nav2_bevplace_bringup_launch.py` 内部的 Nav2 和 RViz，再由本包统一启动，避免同名节点和生命周期管理器重复运行。

每次启动会生成同名导航日志目录：

```text
<session_dir>/导航log/<启动时间>/
├── log/                         # FAST-LIO runtime log
└── nav2_diagnostics/
    ├── nav2_timeseries.csv      # 10 Hz TF、输入、速度、导航进展和路径时序
    ├── nav2_events.csv          # 任务级 Goal/action、异常、恢复、图变化事件
    └── nav2_diagnostics_metadata.json # 配置、动作计数和最终发布者快照
```

常用参数：

```bash
# 不启动雷达和 FAST-LIO，用于上游已经运行的情况
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=$SESSION start_fastlio:=false

# 只启动 Nav2；要求外部已经提供完整 map -> odom -> base_link 和里程计
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=$SESSION start_localization:=false rviz:=true

# 查看完整参数
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py --show-args

# 临时关闭 Nav2 诊断记录
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=$SESSION enable_nav2_diagnostics:=false
```

## 运行检查

```bash
ros2 topic hz /fastlio_nav2/odom
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic echo /cmd_vel --once
```

只有 BEVPlace 候选通过验证并被局部跟踪接受后，`map -> odom` 才会出现。定位尚未接受时，Nav2 等待该 TF 是正常现象。

当前 local costmap 沿用已验证的静态导航配置，没有接入实时障碍层。需要动态避障时，应先确认点云/激光的 frame、时间戳和高度范围，再在 `config/nav2_params.yaml` 中增加 obstacle 或 voxel layer。

## 导航日志判读

`nav2_timeseries.csv` 每 `0.1 s` 记录原始时效数据，重点字段包括：

- `odom_*`、`map_odom_*`、`odom_base_*`：传感器和 TF 时效；
- `cmd_vel_nav_*` 与 `cmd_vel_*`：Nav2 输出和最终底盘速度是否分离；
- `nav_time_sec`、`distance_remaining_m`、`nav_recovery_count`：顶层导航 action 的真实进展；
- `plan_*`、`local_plan_*`：全局/局部路径的时效、长度和终点。全局路径终点可作为 action Goal 的实际规划目标；
- `localization_status`：仅保留定位状态摘要，完整质量文本在事件表中按周期保留。

`nav2_events.csv` 则避免记录每一次 1 Hz 重规划产生的内部 UUID：

- `ACTION`：顶层 `NavigateToPose` 的开始、成功、取消和中止；
- `ACTION_TERMINAL`：内部 action 的 `ABORTED`，用于定位 FollowPath 故障；
- `ACTION_SUMMARY`：内部 `ComputePathToPose/FollowPath` 的开始、成功、取消计数增量；
- `NAVIGATION/recovery_count`：行为树恢复次数变化；
- `GRAPH/publishers`：`/cmd_vel_nav`、`/cmd_vel`、odom 与点云话题的发布者发生变化；
- `ROSOUT/REPEATED`：同类错误按周期聚合，不再每秒刷一行。

## 导航进展与控制器重置

当前进展检查参数为：平移 `0.20 m`、旋转 `0.20 rad`、允许时间 `20 s`。机器人在允许时间内满足平移或旋转任一条件，都会刷新进展基准。

默认定点导航行为树为 `behavior_trees/navigate_to_pose_with_controller_reset.xml`：

- 收到新 Goal 时，先向 `follow_path` action server 发送取消旧 Goal 请求；
- `FollowPath` 首次失败时，取消旧 Goal、清理局部代价地图，再重试一次；
- 重试仍失败时，再次取消旧 Goal，然后进入 Nav2 外层恢复流程；
- `RecoveryNode` 的重试会 halt 并重新进入 `FollowPath` 节点，从而重置行为树侧的 action 状态。

可在启动时临时换用其他行为树：

```bash
ros2 launch fastlio_nav2_bringup nav2_bevplace_navigation.launch.py \
  session_dir:=$SESSION nav_to_pose_bt_xml:=/absolute/path/to/tree.xml
```
