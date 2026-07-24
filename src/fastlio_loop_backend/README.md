# fastlio_loop_backend：建图后的离线回环与栅格图流程

本文只说明 **FAST-LIO 建图结束后** 的离线处理。输入是已经保存好的 mapping session，依次完成：

```text
BEVPlace++ A_all 候选
        ↓
small_gicp 严格几何验证
        ↓
位姿图优化
        ↓
校正地图与动态候选清理
        ↓
Nav2 静态栅格图（PGM + YAML）
```

## 1. 输入与准备

建图结束后的 session 至少应包含：

```text
mapping_sessions/<session_name>/
├── poses_raw.txt
└── keyframes/
    └── *.pcd
```

进入工作区并设置 session：

```bash
cd /home/lwm/clean_fastlio2
source install/setup.bash

export SESSION=/home/lwm/clean_fastlio2/mapping_sessions/<session_name>
```

下面默认只使用 **BEVPlace++ A_all**。BTC、Scan Context 和二者融合的旧回环版本不再作为启动入口或后处理流程。

## 2. 默认 BEVPlace++ A_all 离线回环

首次使用需准备带 CUDA PyTorch 的环境；本工作区默认位置是 `.venv/bevplace`。首次建库使用 `poses_raw.txt`，随后才生成 `poses_optimized.txt`。一条 launch 会依次完成：生成/复用 BEV 图、提取 BEVPlace descriptor、检索候选、`small_gicp` 验证和位姿图优化。

```bash
ros2 launch fastlio_loop_backend bevplace_offline_loop_launch.py \
  session_dir:=$SESSION
```

若 Python 环境或模型不在默认位置，可覆盖：

```bash
ros2 launch fastlio_loop_backend bevplace_offline_loop_launch.py \
  session_dir:=$SESSION \
  bevplace_python:=$PWD/.venv/bevplace/bin/python \
  checkpoint:=$PWD/CNN_weight/model_best.pth.tar
```

主要输出：

```text
bevplace_prepared_accum2/A_all/         # BEV 图、descriptor、top-K 检索表
loop_edges_bevplace_A_all.txt           # BEVPlace 候选边
loop_edges_bevplace_A_all_verified.txt  # small_gicp 通过的边
loop_edges_bevplace_A_all_rejected.txt
loop_edges_bevplace_A_all_debug.txt
loop_edges_bevplace_A_all_used.txt      # 实际用于位姿图优化的边
loop_edges_bevplace_A_all_pruned.txt
loop_edges_bevplace_A_all_residuals.txt
poses_optimized.txt
```

`loop_edges_bevplace_A_all_verified.txt` 是通过几何验证的回环边，`loop_edges_bevplace_A_all_used.txt` 才是最终进入 GTSAM 优化的边。

## 3. 位姿图优化（单独重跑时）

优化器会继续执行 raw 一致性、聚类支持、去重和残差剔除，最终只使用稳定的回环边。

```bash
ros2 run fastlio_loop_backend pose_graph_optimizer_offline_node --ros-args \
  --params-file $(ros2 pkg prefix fastlio_loop_backend)/share/fastlio_loop_backend/config/pose_graph_optimizer_offline.yaml \
  -p session_dir:=$SESSION \
  -p loop_edges_file:=loop_edges_bevplace_A_all_verified.txt \
  -p output_poses_file:=poses_optimized.txt \
  -p used_loop_edges_file:=loop_edges_bevplace_A_all_used.txt \
  -p pruned_loop_edges_file:=loop_edges_bevplace_A_all_pruned.txt \
  -p residuals_file:=loop_edges_bevplace_A_all_residuals.txt
```

输出：

```text
poses_optimized.txt
loop_edges_bevplace_A_all_used.txt
loop_edges_bevplace_A_all_pruned.txt
loop_edges_bevplace_A_all_residuals.txt
```

`loop_edges_bevplace_A_all_used.txt` 才是实际参与优化的回环边；通过 small_gicp 的其他边可能因聚类、去重或残差检查而不被最终采用。

## 4. 重建校正地图

使用 `poses_optimized.txt` 将原始关键帧重新拼接为校正地图：

```bash
ros2 launch fastlio_loop_backend corrected_map_builder_launch.py \
  session_dir:=$SESSION
```

输出：

```text
corrected_map.pcd
```

如需在优化前检查原始轨迹拼接质量，可额外运行：

```bash
ros2 launch fastlio_loop_backend map_rebuilder_launch.py \
  session_dir:=$SESSION \
  poses_file:=poses_raw.txt \
  output_pcd:=raw_rebuild_map.pcd
```

## 5. 清理动态候选与生成概率图

动态清理节点按多帧可见性、pairwise hit/free 和时序复查标注动态或不确定物体。默认保守：`cleaned_corrected_map.pcd` 主要用于诊断；`red_yellow_removed_map.pcd` 会移除红色动态候选和黄色不确定候选，适合作为后续栅格图输入。

```bash
ros2 launch fastlio_loop_backend dynamic_map_cleaner_launch.py \
  session_dir:=$SESSION \
  poses_file:=poses_optimized.txt
```

主要输出：

```text
cleaned_corrected_map.pcd
red_yellow_removed_map.pcd
removed_dynamic.pcd
colored_dynamic_debug.pcd
dynamic_voxels.csv
voxel_probability_map.pcd
voxel_probability_map.csv
```

## 6. 生成 Nav2 静态栅格图

高程地图节点使用清理后的 `red_yellow_removed_map.pcd` 和 `voxel_probability_map.csv`。输出的静态图采用 Nav2 三值约定：占据 `0`、未知 `127`、空闲 `254`。

```bash
ros2 launch fastlio_loop_backend elevation_map_builder_launch.py \
  session_dir:=$SESSION \
  input_pcd:=red_yellow_removed_map.pcd \
  input_probability_csv:=voxel_probability_map.csv \
  output_cropped_pcd:=elevation_cropped_map.pcd
```

主要输出：

```text
elevation_cropped_map.pcd
elevation_map.csv
elevation_map.pgm
elevation_state_debug.pgm
elevation_nav2_static_map.pgm
elevation_nav2_static_map.yaml
elevation_costmap.pgm
elevation_costmap.yaml
```

用于 Nav2 的最终栅格图是：

```text
elevation_nav2_static_map.yaml
elevation_nav2_static_map.pgm
```

如果希望保留所有黄色不确定物体，只需把第 9 步的 `input_pcd` 改为 `cleaned_corrected_map.pcd`。如果没有运行第 8 步，可将 `input_pcd` 设为空字符串，让节点按 `poses_optimized.txt + keyframes/*.pcd` 重建输入，但这不会使用动态清理的概率辅助证据。






## 7. 一次性命令顺序

```text
1. BEVPlace++ A_all 候选
2. small_gicp 几何验证
3. 位姿图优化
4. 重建 corrected_map.pcd
5. 动态候选清理
6. 生成 elevation_nav2_static_map.yaml + .pgm
```
