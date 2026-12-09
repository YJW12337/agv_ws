# 黄线纠正链路：所有阈值与限制

按数据流顺序列出。参数名可直接 `ros2 param set /<node> <name> <value>`（除特别注明）。
默认值以当前源码为准；`waypoint_docking_launch.py` 里的启动参数可能覆盖默认值。

链路：

```
相机 RGB/深度
  → yellow_line_detector（HSV/ROI/深度 → metrics + lines）
  → yellow_line_segment_gate（路线段门控 → /active）
  → yellow_line_avoid（选线/触发/偏置/补偿账本 → /cmd_vel）
  → path_follower（避让补偿 + 直行纠偏/重瞄）
  → turn_on_robot 底盘（占空比映射/平滑/超时）
```

---

## 0. 先看最常卡住纠偏的 6 个限制

| 限制 | 默认 | 位置 | 卡住时的表现 |
|---|---|---|---|
| `max_lateral_error_m` | **2.5**（12-01 由 1.5 放宽） | 门控节点 | 车被推开 >该距离 → `gate=0`，看见黄线也不推 |
| `lat_max_m` | 0.55 m | avoid | 线横向距离 ≥0.55 m → 不推（自然停车条件） |
| `max_bias_angular` | 0.25；**你现场常传 0.06** | avoid / launch | 偏置被截到 0.06 rad/s（约 3.4°/s），几乎总是顶到上限 |
| `lane_max_offset_m` | 4.0 m | avoid | 累计同向横移额度用完 → 不再同向推 |
| `straight_steer_max_cte` | 4.0 m（旧版 0.60） | path_follower | 残余 cte 超限 → 停车重瞄，可能转回黄线一侧 |
| `yellow_lat_freeze_enable` | true | verifier | 避让期间冻结发布位姿横向，之后持续扣 lat_offset；每换直道刷新 |
| `avoid_comp_lateral_enable` | false | path_follower | 定位层已扣横向时关闭，只保留航向补偿 |
| `avoid_comp_max_residual_m` | 0.10 m | path_follower | legacy 补偿最多只能比实测 cte 多 0.10 m；动态/冻结模式下不生效 |

> 注意：`lane_k=0.60`、`m_per_unit≈0.488 m/单位`，所以目标偏置 ≈1.23×lat_m。
> 当 `max_bias_angular=0.06` 时，横向 5 cm 以上就饱和到 0.06 rad/s——
> 实际一直在用上限，调 `lane_k`/`k_offset` 基本没感觉。

---

## 1. 检测（yellow_line_detector_node）

| 参数 | 默认 | 作用 / 超过会怎样 |
|---|---|---|
| `h_min/h_max` | 16 / 40 | HSV 色相范围；不在范围内不算黄线 |
| `s_min/s_max` | 70 / 255 | 饱和度下限；灰/白地面被排除 |
| `v_min/v_max` | 70 / 255 | 亮度下限；暗部噪声被排除 |
| `roi_top_ratio` | 0.45 | 只看图像下方 55%（地面） |
| `min_area` | 300 px | 最大连通域小于它 → 不输出检出 |
| `process_scale` | 1.0 | 降采样省 CPU；会影响 `min_area` 的实际尺度（已做归一） |
| `blur_ksize` / `morph_ksize` | 5 / 5 | 去噪核 |
| `process_rate_hz` | 15（launch） | 识别频率；节点默认 0=每帧 |
| `enable_depth` | true | 深度不可用时退回几何模型 |
| `depth_require_color_frame` | true | 深度 frame 与彩色不一致 → 深度字段置 0，退回几何模型 |
| `depth_scale_m` | 0.001 | 深度原始值→米 |
| `depth_window_px` | 5 | 深度取样窗口 |
| `depth_timeout_sec` | 0.4 | 深度过期 → 深度不可用 |
| `depth_near_row_frac` | 0.90 | 近采样行；Astra USB2 上 >0.94H 深度基本无效 |
| `depth_far_row_frac` | 0.75 | 远采样行；<0.72H 基本无效 |

检测器还会输出 `y_bottom`（线可见段最低行），供 avoid 选线用。

---

## 2. 选线与触发（yellow_line_avoid）

| 参数 | 默认 | 作用 / 超过会怎样 |
|---|---|---|
| `steer_mode` | lane | lane=按线推；line=单线 offset 模式 |
| `lane_trigger_mode` | distance | distance=用米制 `lat_m`；offset=用归一化 offset |
| `line_timeout_sec` | 0.35 s | metrics/lines 超过它 → 视为无新数据 |
| `input_timeout_sec` | 0.30 s | `/cmd_vel` 断流 → 停发（按 `stale_policy`） |
| `enable_timeout_sec` | 0.5 s | 门控 `/active` 断流/为 0 → 停止介入 |
| `max_abs_offset` | 1.0 | metrics offset 超出 ±1 → 该帧强制判为“未检出”（外推不可信） |
| `max_abs_offset_far` | 3.0 | distance 模式下，线列表允许的底行 offset 上限 |
| `near_line_row_frac` | 0.85 | 可见段最低行 ≥0.85·(H−1) 的线才参与；否则视为远处碎片 |
| `skip_when_straddling` | true | 左右两侧都有线 → 认为在车道内，不推 |
| `offset_deadband` | 0.05 | 线在正中死区内 → 不推 |
| `lat_full_m` | 0.35 m | ｜lat｜<0.35 全幅 |
| `lat_max_m` | 0.55 m | ｜lat｜≥0.55 → 不推（避让的自然停车条件） |
| `edge_gain` | 0.5 | 0.35~0.55 m 之间只给半幅 |
| `lane_max_offset_m` | 4.0 m | lat_acc 额度；同向累计到该值 → 停止同向推 |
| `max_turn_deg_per_episode` | 0（关闭） | 单次介入转角预算；>0 时达到即停 |
| `stop_offset` | 0.60 | offset 模式：全幅外沿 |
| `edge_stop_offset` | 0.75 | offset 模式：到此为止不再推 |
| `skip_when_straddling` 的判定带 | `offset_deadband` ~ `max_abs_offset` | 两侧线都落在 0.05~1.0 内才算跨骑 |
| `inplace_close_lat_m` | 0.20 m | 停车微推：｜lat｜≤0.20 才允许 |
| `inplace_close_offset` | 0.25 | offset 模式的停车微推门 |
| `inplace_max_bias` | 0.03 rad/s | 停车微推的偏置上限 |
| `inplace_arm_delay_sec` | 1.5 s | 停稳多久后才允许微推 |
| `min_moving_vx` | 0.02 m/s | 低于它视为停车；默认不允许停车介入 |
| `allow_in_place_avoidance` | false | true 才允许停车/原地转时介入 |
| `arm_delay_sec` | 0.8 s | 刚起步/刚转完的 0.8 s 内不介入 |

---

## 3. 增益、输出与弛豫（yellow_line_avoid）

| 参数 | 默认 | 作用 / 限制 |
|---|---|---|
| `lane_k` | 0.60 | lane 模式增益 (rad/s per 单位横向误差) |
| `k_offset` | 0.60（launch）；你现场常用 0.4 | offset/单线模式增益 |
| `k_angle` | 0.0 | 航向角前馈增益；0=不用 |
| `angle_zero_deg` | 0.0 | 视为“直行”的线角度零点 |
| `max_bias_angular` | 0.25（launch）；你现场常用 0.06 | **单次叠加偏置上限** |
| `max_output_angular` | 0.45 rad/s | 输入+偏置后的总角速度上限；path_follower 自己最多 0.4，所以高转弯时只剩 0.05 空间 |
| `bias_tau_sec` | 0.20 s | 偏置一阶滤波；0=直通 |
| `angle_hold_ratio` | **1.0**（所有段默认） | 停止出力后航向补偿保留比例；0=完全回正，0.5=只回一半，1=不恢复。2026-12-03 全部改为 1.0 |
| `angle_hold_ratio_overrides` | **空**（可选） | 按直道段号覆盖上面的比例，如 `2=0.5,4=0.8`；默认空=所有段都用 1.0（必须用 `=`，不能用 `:`） |
| `segment_topic` | `/yellow_line_segment_gate/segment` | 门控段号；避让 episode 开始时锁存，用于查 overrides |
| `angle_decay_after_sec` | 3.0 s | 停止出力后先等多久再弛豫 |
| `angle_decay_tau_sec` | **30.0 s**（12-01 由 10 改） | 弛豫时间常数；约 30 s 走完 63% 差距。某段 ratio=1.0 时对该段失效 |
| `linear_slowdown_gain` | 0.0 | >0 时边避让边减速 |
| `invert_steer` | false | 相机镜像/倒装时反转方向 |
| `stale_policy` | zero（独立跑）；launch 用 silent | 上游静默时是否持续发零速 |

---

## 4. 路线段门控（route_segment_gate）

| 参数 | 默认 | 作用 / 限制 |
|---|---|---|
| `straight_only` | true | 只在长直线段放行 |
| `active_segments` | `1,2,3,4,5,6` | 允许的段号；第 7 段回程不触发 |
| `min_straight_len_m` | 50.0 m | 多长算一条直线段 |
| `segment_margin_m` | 1.0 m | 段首/段尾各 1 m 不放行（进弯/原地转/换段） |
| `max_lateral_error_m` | **2.5 m**（12-01 由 1.5 放宽） | 投影到路线横向距离超限 → off-route，门控关闭 |
| `forward_window_m` | 20.0 m | 投影只向前搜 20 m，防止自交路线跳段 |
| `back_window_m` | 2.0 m | 允许向后 2 m 的抖动 |
| `init_motion_min_m` | 0.6 m | 车至少移动这么远才做首次方向初始化 |
| `init_hist_sec` | 2.5 s | 用最近 2.5 s 的运动方向初始化进度 |
| `reinit_after_off_frames` | 30 帧（10Hz=3 s） | 连续 off-route 3 s 后清进度重锁 |
| `tf_timeout_sec` | 0.05 s | TF 查不到 → 本帧不放行 |
| `publish_rate_hz` | 10 Hz | 门控刷新率 |
| `path_tracking_topic` | `/path_tracking/active` | 必须为 true（path_follower 在跟踪） |
| 段检测常量 | 转弯点：边 <0.15 m 且 ｜dyaw｜>20°；航向突变 >25°；段长 ≥50 m | 改路线后段号可能变 |

---

## 4.5 定位横向冻结（verifier 发布的 map->odom）

| 参数 | 默认 | 作用 / 限制 |
|---|---|---|
| `yellow_lat_freeze_enable` | **true**（YAML） | 避让 active 时冻结发布位姿的横向分量，之后持续扣 lat_offset；每换直道清零 |
| `yellow_lat_normal_topic` | `/yellow_line_segment_gate/normal` | 门控发布的当前直段左法向 `[nx,ny,segment]` |
| `yellow_lat_max_m` | 4.0 m | 冻结横向位移限幅 |
| 测量来源 | 原始 `map->base` | `latest_map_t_odom_ × odom->base`，不是发布的 TF，无反馈 |
| 刷新/清零条件 | **完整定位修正被接受**（停靠纠偏 accept / 手动初值） | 修正后的位姿已准确，之前的 offset 直接丢弃；**不跨直道清零、不回放** |
| 跨直道 | offset 保持 | 下一次 active 用新直道法向重新冻结基准，并在旧 offset 上累加 |
| `yellow_offset_enable` | false | 旧的固定 TF 偏移，仅备用 |

下游（path_follower/门控/原地转向到达/停靠纠偏/RViz）都使用这个修正后的 TF。

---

## 5. path_follower 侧的补偿与限制

| 参数 | 默认 | 作用 / 限制 |
|---|---|---|
| `avoid_comp_lateral_enable` | **false**（launch） | 定位层已冻结横向并扣 offset 时关闭，避免横向扣两次；航向 `comp_h` 仍保留 |
| `avoid_measured_offset_enable` | false（launch，fallback） | 仅在不使用定位层冻结时启用；path_follower 内部按实测 Δcte 记账 |
| `avoid_measured_offset_hold_sec` | 15.0 s | fallback 模式下最后一次 active 后继续测量 Δcte 的时长 |
| `avoid_measured_offset_max_m` | 4.0 m | fallback 模式下的 offset 限幅 |
| `avoid_comp_enable` | true | 是否消费 `/yellow_line_avoid/applied`（legacy 模式用） |
| `avoid_comp_max_residual_m` | 0.10 m（launch） | legacy 补偿最多比实测 cte 多 0.10 m；动态 offset 模式下不生效 |
| `straight_steer_max_cte` | 4.0 m（源码；旧版 0.60） | 残余 cte 超限 → 停车重瞄（可能转回黄线侧） |
| `straight_steer_max_wz` | 0.25 rad/s（launch） | 直行边走边转的角速度上限 |
| `straight_steer_vx` | 0.12 m/s | 有偏差时的限速 |
| `straight_steer_dead_deg` | 0.5° | 航向死区 |
| `straight_steer_dead_m` | 0.02 m | 横向死区 |
| `straight_steer_k_theta` | 1.0 | 航向增益 |
| `straight_steer_k_cte` | 0.6 | 横向增益 |
| `max_angular_speed` | 0.4 rad/s（launch） | path_follower 自身角速度上限 |
| `max_speed` | 0.25 m/s | 线速度上限 |
| `cte_reaim_cooldown_sec` | 3.0 s | 两次停车重瞄的最小间隔 |
| `in_place_skip_deg` | 30° | 到点/换段时小于该角度不原地转 |
| `in_place_max_cte` | 0.20 m | 非 straight_steer 模式下，超过就停车重瞄 |
| `arrive_lateral_sanity_m` | 6.0 m | 到达判定允许的横向偏差 |

默认由**定位层做横向冻结（4.5）**：verifier 改发布的 `map->odom` 横向，path_follower
的横向补偿关闭（`avoid_comp_lateral_enable=false`），只保留航向补偿 `comp_h`。
path_follower 内部的实测 Δcte offset（`avoid_measured_offset_*`）是 fallback，
默认关闭；仅在不用定位层冻结时开启。

legacy 方案一（2026-11-30）仍保留：`avoid_comp_enable=true` 且横向补偿开启时，
避让 active 段结束用 `cte` 实测变化对账 `lat_acc`，受
`avoid_comp_max_residual_m` 限制。verifier 的固定 TF 偏移（`yellow_offset_enable`）
默认关闭，仅作备用。

---

## 6. 底盘执行限制（turn_on_robot）

| 参数/常量 | 默认 | 作用 / 限制 |
|---|---|---|
| `cmd_vel_timeout_ms` | 500 ms | `/cmd_vel` 断流 → 目标占空比归零（唯一失联刹车） |
| 占空比一阶滤波 | τ≈0.6 s（`duty_smooth_divisor=30`） | 转向响应滞后；偏置不能频繁抖 |
| `MIN_DUTY/MAX_DUTY` | ±1000 | 占空比硬限幅 |
| `DUTY_GAIN` | 750 | m/s → duty |
| `turn_scale` | 1.0 | 转向标定系数 |
| `deadzone_gate_duty` | 50 | 右轮倒车死区补偿的生效上限 |
| `rotate_breakaway_duty` | 100 | 纯原地转的起步地板 |
| 纯原地转分支 | ｜wz｜>0.02 且 ｜vx｜<0.01 | 会触发 100 duty 的原地转，黄线节点默认用 `allow_in_place_avoidance=false` 避开 |
| yaw 死区 | 10°，仅作用于 **odom 反馈** | 不影响 cmd_vel；不会吃黄线偏置 |

---

## 7. “看见了但没纠正”的排查顺序

1. `line_detected` 是否为 1（CSV）→ 否：查 HSV/ROI/min_area/相机/`color_topic`。
2. `gate` 是否为 1 → 否：查段号、`segment_margin_m`、`max_lateral_error_m`、TF、`init_motion_min_m`。
3. `offset` 是否在 ±1 内、线是否到 `near_line_row_frac` → 否：远处碎片/外推被拒。
4. `lat_m` 是否有效且 <`lat_max_m` → 否：深度无效/线太远/几何模型外推失败。
5. 是否跨骑（两侧都有线）→ `skip_when_straddling=true` 时不推。
6. `active` 是否为 1 → 否：查 `min_moving_vx`、`arm_delay_sec`、`inplace_*`、`enable_timeout`。
7. `bias_wz` 是否顶到 `max_bias_angular`（你的现场是 0.06）→ 是：增益再大也没用，要调上限。
8. 实际 `out_wz` 与 `in_wz` 差值是否被 `max_output_angular=0.45` 截断。
9. 避让后是否被 path_follower 的补偿/重瞄拉回：
   - `avoid_comp_max_residual_m=0.10` 是否留下残余；
   - `straight_steer_max_cte=4.0` 是否触发停车重瞄（旧版 0.60 很容易触发）。
