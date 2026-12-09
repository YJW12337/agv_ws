"""Reactive yellow-line avoidance inserted between /cmd_vel and the chassis.

The chassis (turn_on_robot) subscribes to a single Twist topic. Nav2's
velocity_smoother and behavior_server, keyboard teleop and path_follower all
publish /cmd_vel, so the cleanest intervention is a relay that biases the
angular velocity away from the detected line and republishes on another topic:

    /cmd_vel  -->  yellow_line_avoid_node  -->  /cmd_vel_avoid  -->  chassis
                                               (set cmd_vel_topic:=/cmd_vel_avoid)

This node does NOT touch localization. Avoidance is a reactive control-layer
behaviour: it only needs the current command and the line bearing.

Sign convention (REP-103): +angular.z turns left. The detector reports
offset_norm > 0 when the line is to the right of the image centre, so steering
away means +angular.z for a line on the right and -angular.z for a line on the
left: bias = k_offset * offset_norm. Set invert_steer:=true if the camera is
mounted mirrored/rotated.

Safety behaviour:
  * input cmd_vel silent for input_timeout_sec -> publish zero Twist at the
    output rate (the chassis needs a sustained zero to stop, same watchdog
    pattern as fastlio_nav2_localization's cmd_vel_safety_stop_node);
  * line data older than line_timeout_sec -> bias decays back to zero;
  * bias is rate-limited by a first-order filter and clamped.
"""

import copy
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray, Int32


class YellowLineAvoidNode(Node):
    def __init__(self):
        super().__init__('yellow_line_avoid')

        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/cmd_vel_avoid')
        self.declare_parameter('line_metrics_topic', '/yellow_line_detector/metrics')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('input_timeout_sec', 0.30)
        self.declare_parameter('line_timeout_sec', 0.35)
        # What to do when the upstream stops publishing:
        #   zero   - keep publishing zero Twist (standalone safety relay);
        #   silent - stop publishing, so keyboard teleop on the output topic is
        #            not fought when the upstream (e.g. path_follower) is idle.
        self.declare_parameter('stale_policy', 'zero')
        # Repulsion law.
        self.declare_parameter('k_offset', 0.60)          # rad/s per unit offset_norm
        # ---- 避让模式 ----
        # line = 老行为（单线外推）。
        # lane = 现在也是「只挑一条线往外推」：优先处理**离画面中心最近**的那条线。
        #        （车道中心模式已去掉：两次实测里它分别被一个假双线和一次真双线放大成
        #          满偏置左拉 8.3°，见 2026-11-21 10:36。）
        self.declare_parameter('steer_mode', 'lane')
        # 左右两侧同时各看到一条线 → 车在车道内，不推（避免对着一条线满偏置甩出去）。
        # 关掉它就是“不管几条、只推最近那条”。
        self.declare_parameter('skip_when_straddling', True)
        self.declare_parameter('line_list_topic', '/yellow_line_detector/lines')
        self.declare_parameter('lane_k', 0.60)            # rad/s per unit lane error
        # 姿态项（主项）：线在画面里的倾角就是车相对线的航向误差。
        # 平行线场景下，先修“歪”比先修“偏”重要——横向偏移本身也会随姿态变化。
        self.declare_parameter('k_angle', 0.0)          # rad/s per degree
        # 把「实际加进去的修正量」累计起来发布，供跟踪器从参考里扣掉（不让跟踪器
        # 把避让当成跟踪误差反过来修正）。跟踪器侧对应 avoid_comp_* 参数。
        self.declare_parameter('applied_topic', '/yellow_line_avoid/applied')
        # 车与线平行时读到的 angle_deg（相机安装零位），实测后填这里
        self.declare_parameter('angle_zero_deg', 0.0)
        # 只看到一条线时用的半宽估计（归一化）；两条都看到时会实时更新。
        self.declare_parameter('lane_halfwidth_default', 0.40)
        self.declare_parameter('lane_halfwidth_min', 0.10)
        self.declare_parameter('lane_halfwidth_max', 0.90)
        # 累计横向补偿上限 (m)：到上限后不再继续往外推，防止「看到一次就偏一点」的棘轮效应。
        # 2026-11-25 用户要求放宽到 2.0 m。注意这条已经基本不再起"防超界"作用：
        #   - 实际会被推多远，主要由"线的横向距离一旦超过 lat_max_m(0.55) 就停推"决定，
        #     这个 cap 只在"线一直贴在同一距离带上"时才会生效；
        #   - 侧向几何余量只有 ~1.0 m（过道宽 3.0~3.3、路径居中、车半宽 0.35），
        #     2.0 名义上允许把车推出过道，真正兜底的是 band + 障碍物停车（前向、半宽 0.3）；
        #   - 补偿 lat_acc 也能累到 2.0，若它与实际位移不符，cte_eff=cte−comp 会把跟踪器
        #     往反方向带。建议配合 lat 时间一致性门 使用，或运行时先试 0.6~0.8。
        # 2026-11-30 用户要求：2.0 → **4.0**。FAST-LIO 现在存在固定的横向偏移、短时间修不回来，
        # 黄线纠正可能要在一段直道里反复介入把车让开很远；横移账本上限放宽，让补偿能跟上
        # 实际位移，不再因为"额度用完"而停止同向推。仍然只会让到"离黄线 lat_max_m 0.55m"为止，
        # 4.0 只是账本上限（真正防过界的是 0.55 触发带 + 跟踪器的重瞄门 4.0）。
        self.declare_parameter('lane_max_offset_m', 4.0)
        # 合理性门：归一化 offset 超出 ±此值的线一律丢弃。
        # 2026-11-20 16:22 实测：拟合线在画面外外推，offset 在 −1.8 和 +2.0 之间
        # 逐帧跳，避让照着它一路往右推，把车带偏 0.77m 触发重瞄。
        self.declare_parameter('max_abs_offset', 1.0)
        # 起步稳定门：速度连续 >= min_moving_vx 达这么久才允许介入。
        # 原地转结束那一两帧速度刚过阈值时，姿态还在稳定，不该被黄线接管。
        self.declare_parameter('arm_delay_sec', 0.8)
        # 介入信任带的上界：|offset| >= 此值的线一律不推。
        # 两个理由：
        #  1) 线滑到画面边缘时，底部外推的 x 主要由远处一小段拟合方向决定，不可信
        #     （2026-11-20 16:22 的 ±1.8 跳变就是这么来的，才有 max_abs_offset 兜底）；
        #  2) 车已经在往外转，剩下的靠惯性，继续推只会因为
        #     “检测超时 0.35s + 偏置衰减 + 底盘滞后 0.6s”而过冲。
        # 2026-11-21 15:48 那次跟踪里，第 3/5 段全部 6 次真实介入都发生在
        # |offset| 0.68~0.85 —— 正是这段被外推污染的边缘带；每脚 3~6°、
        # 一脚接一脚把车横推出去，补偿量又冻结，最终第 3 段偏右 0.55m、
        # 第 5 段偏左 0.36m。0.85 -> 0.60 后这些介入全部不发生。
        self.declare_parameter('stop_offset', 0.60)
        # ---- 分段信任带（2026-11-24）----
        # |offset| < stop_offset            → 全幅推
        # stop_offset <= |offset| < edge_stop_offset → 只给 edge_gain 倍（半幅）
        # |offset| >= edge_stop_offset      → 不推
        # 目的：边缘帧不再"全丢"（11-24 那次 75 帧里 64 帧落在 0.6 以外，等于没介入），
        # 但半幅 + 段级预算也挡得住 11-21 那种连推棘轮。
        self.declare_parameter('edge_stop_offset', 0.75)
        self.declare_parameter('edge_gain', 0.5)
        # ---- 横向距离反投影（2026-11-24，方法二）----
        # 用「底行 x + 拟合角度 + 相机高度」把黄线反投影到地面，得到线在**车当前位置**
        # 的横向距离 (m)，触发/增益改按米算，比 offset_norm 有物理意义。
        # 模型：相机光轴水平（俯仰 0，与雷达一致）、像元正方、参考行 = 图像底行。
        # 推导中焦距/视场角全部消掉，只需要 高度 h、宽高 W/H：
        #   lat(y) = 2·h·(x(y) − W/2) / (2y − H)
        #   lat_car = lat_b − (lat_m − lat_b)/(k−1),  k=(H/2)/(y_m − H/2)
        #   （x(y_m) = x_b + tan(angle)·(y_m − y_b)，线在中间行的位置由拟合角度外推）
        self.declare_parameter('lane_trigger_mode', 'distance')   # distance | offset
        # 2026-11-25 实测（配准深度）：可见地面在相机下方 0.366 m（IQR ±3 mm，80 样本），
        # 且 y 随行距不变 → 相机光轴水平、俯仰 0 成立。深度可用时以深度为准，这个高度
        # 只给"无深度（近场盲区<0.8m / 未配准）"的几何模型兜底用。
        self.declare_parameter('cam_height_m', 0.366)
        self.declare_parameter('cam_img_width', 640)
        self.declare_parameter('cam_img_height', 480)
        self.declare_parameter('cam_mid_row_frac', 0.62)     # 第二个采样行(图像高度的比例)
        # 2026-11-28 暂停加宽（用户要求）：维持 0.35/0.55。15:38 那轮线是一直能看到的
        # （det=1、lat 0.2~0.7 都有），卡死的是 episode 预算，不是触发带。
        self.declare_parameter('lat_full_m', 0.35)           # |横向距离| 以内全幅
        self.declare_parameter('lat_max_m', 0.55)            # 到此外沿只给 edge_gain；再远不推
        self.declare_parameter('inplace_close_lat_m', 0.20)  # 停车微推: 线离车中心这么近才推
        self.declare_parameter('max_abs_offset_far', 3.0)    # distance 模式下放宽的 offset 合理性门
        # 选线的「近场」门（2026-11-28）：可见段最低行必须 ≥ 这个比例·(H−1) 才参与推，
        # 通过后再选 y_bottom 最大（最近）的那条。0.85H≈row408，对应地面横向 ±0.70 m，
        # 覆盖 lat_max_m 0.55 的整个触发带；远处碎片（靠近消失点、y_bottom 只有 0.75H 左右）
        # 因此不参与推。<=0 或旧 8/4 字段消息 → 退回「|底行 offset| 最小」的旧选线。
        self.declare_parameter('near_line_row_frac', 0.85)
        # 单次介入的转角预算 (deg)：一次介入累计转这么多就停，防止延迟导致过避。
        # 线消失 0.5s 后本轮到结束，下一条线重新计。
        # 2026-11-28 按用户要求**关闭**（10° 的“50 秒冷却”就是它）：15:38 轮末段线一直可见，
        # 前一脚 4.7 s 花完 9.1° 就把整段锁死 58 s，之后一直不推 → 压线。现在不再按累计转角
        # 锁死；自然停车条件是「线离开触发带（|lat| > lat_max_m）」或线消失。0 = 关闭。
        # 过避由 lat_max_m / 分段信任 / max_bias / lane_max_offset_m(2.0) 兜。
        self.declare_parameter('max_turn_deg_per_episode', 0.0)
        self.declare_parameter('max_bias_angular', 0.25)  # rad/s
        self.declare_parameter('offset_deadband', 0.05)
        self.declare_parameter('bias_tau_sec', 0.20)      # 0 = no extra filtering
        # 补偿弛豫：避让停止出力 `angle_decay_after_sec` 后，累计转角 angle_acc 按
        # τ=angle_decay_tau_sec 回 0（让车头恢复与路径平行），横移 lat_acc 保留。
        # 0 = 关闭（退回"整段冻结"的旧行为）。
        # 2026-11-25 用户要求"恢复变慢"：5.0/2.0 -> 10.0/3.0。
        # 2026-12-01 用户要求 τ 10.0 -> 30.0：停止推后先等 3 s，再按 τ=30 s 弛豫；
        # τ 是"走完 63% 差距"的时间。
        # 注意：某段 ratio=1.0 时（默认 overrides 里的第 3 段），该段的弛豫目标=当前值，
        # 这两个参数对该段失效；其余默认 0.5 的段仍按"约 30 s 回到一半附近"弛豫。
        self.declare_parameter('angle_decay_tau_sec', 30.0)
        self.declare_parameter('angle_decay_after_sec', 3.0)
        # 弛豫的**目标比例**：0 = 完全恢复（旧行为），0.5 = 只恢复一半（保留一半转角
        # 作为长期偏置）。2026-11-25 用户要求 0.5：推完不要完全回正，留一半"让出去"的
        # 角度。注意这会让跟踪器稳态多出一个 (kθ/kc)·(保留角) 的横向偏移。
        # 2026-11-30 曾定调 0.5（只回一半）。2026-12-01 只有第 3 直道 1.0；
        # 2026-12-03 用户要求：**所有直道都 1.0，避让纠正后完全不恢复**。
        # 0 = 完全回正；1 = 不恢复。
        # 注意：ratio=1.0 时 angle_decay_after_sec / angle_decay_tau_sec 失效。
        self.declare_parameter('angle_hold_ratio', 1.0)
        # 默认空 = 所有段都用 angle_hold_ratio(1.0)。要按段覆盖时写 "2=0.5,4=0.8"。
        # 必须用 '=' 不能用 ':'（YAML 会把 '3:1.0' 当六十进制 181.0）。
        self.declare_parameter('angle_hold_ratio_overrides', '')
        self.declare_parameter('segment_topic', '/yellow_line_segment_gate/segment')
        self.declare_parameter('max_output_angular', 0.45)
        self.declare_parameter('invert_steer', False)
        # Optional: slow down while steering away (0 = keep speed).
        self.declare_parameter('linear_slowdown_gain', 0.0)
        # The chassis has a pure-rotation branch when |vx|<0.01 and |wz|>0.02
        # (breakaway duty). Do not create in-place spins unless asked to.
        self.declare_parameter('allow_in_place_avoidance', False)
        self.declare_parameter('min_moving_vx', 0.02)
        # ---- 停车微推（2026-11-24，按用户要求只在"黄线很近"时触发）----
        # 车停住（vx < min_moving_vx）、当前没有转向指令（|in_wz| 很小，避免和跟踪器
        # 自己的原地转抢）、停稳 inplace_arm_delay_sec 之后，如果线就在车头正前方
        # （|offset| <= inplace_close_offset），允许一个很小的角速度纠正。
        # 其余停车场景仍然一律不介入（原来的行为）。
        self.declare_parameter('inplace_close_offset', 0.25)
        self.declare_parameter('inplace_max_bias', 0.03)     # rad/s
        self.declare_parameter('inplace_arm_delay_sec', 1.5)
        # Optional external enable gate (e.g. route_segment_gate_node's
        # ~/active). Empty = always enabled. If the gate stops publishing,
        # avoidance turns off after enable_timeout_sec (fail-safe).
        self.declare_parameter('enable_topic', '')
        self.declare_parameter('enable_timeout_sec', 0.5)
        # Diagnostics: one CSV row per log_rate_hz (same folder/prefix style as
        # path_follower's nav_follow_*.log). Set log_enabled:=false to disable.
        self.declare_parameter('log_enabled', True)
        self.declare_parameter('log_dir', os.path.expanduser('~/cleaner/mapping_sessions/导航log'))
        self.declare_parameter('log_rate_hz', 10.0)

        self._last_cmd = None
        self._last_cmd_stamp = 0.0
        self._line_detected = False
        self._lines = []            # 多线：[offset_norm, ...]，按 x 从左到右
        self._lines_stamp = 0.0
        self._lane_halfwidth = 0.0  # 最近一次两条线都在时估出的半宽
        self._angle_acc = 0.0       # 累计施加的转角（正=向左）
        self._lat_acc = 0.0         # 累计造成的横向位移（正=向左）
        self._tracking_prev = False
        self._path_sig = None
        self._moving_time = 0.0
        self._stopped_time = 0.0    # 连续静止时长（停车微推的 arm delay 用）
        self._no_push_time = 0.0    # 连续未出力的时长（angle_acc 弛豫用）
        self._angle_hold_target = None  # 本次弛豫的目标值（开始衰减时锁定）
        self._in_episode = False
        self._episode_turn = 0.0
        self._episode_lost = 0.0
        self._line_offset = 0.0
        self._line_stamp = 0.0
        self._bias = 0.0
        self._last_tick = time.monotonic()
        self._start_time = self._last_tick
        self._enable = True
        self._enable_stamp = 0.0
        self._log_file = None
        self._log = None
        self._log_path = ''
        self._log_last = 0.0
        self._log_rows = 0
        self._was_active = False
        self._segment = 0
        self._segment_stamp = 0.0
        self._episode_segment = None
        if self.get_parameter('log_enabled').value:
            self._open_log()

        self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self._on_cmd, 10)
        self.create_subscription(
            Float32MultiArray, self.get_parameter('line_metrics_topic').value,
            self._on_metrics, 10)
        enable_topic = str(self.get_parameter('enable_topic').value)
        if enable_topic:
            self.create_subscription(Bool, enable_topic, self._on_enable, 10)
        segment_topic = str(self.get_parameter('segment_topic').value)
        if segment_topic:
            self.create_subscription(Int32, segment_topic, self._on_segment, 10)
        self.create_subscription(
            Float32MultiArray, self.get_parameter('line_list_topic').value,
            self._on_lines, 10)

        rate = float(self.get_parameter('rate_hz').value)
        self.pub = self.create_publisher(Twist, self.get_parameter('output_topic').value, 10)
        self.pub_active = self.create_publisher(Bool, '~/active', 10)
        self.pub_applied = self.create_publisher(
            Float32MultiArray, self.get_parameter('applied_topic').value, 10)
        self.create_subscription(Bool, '/path_tracking/active', self._on_tracking, 10)
        # 和跟踪器同步：真正换了路径才清累计补偿（跟踪器在同一时刻清自己的那份）。
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        self.create_subscription(
            Path, '/teach_path', self._on_path,
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_status = self.create_publisher(Float32MultiArray, '~/status', 10)
        self.create_timer(1.0 / max(rate, 1.0), self._tick)

        self.add_on_set_parameters_callback(self._on_param_update)

        self.get_logger().info(
            f'{self.get_parameter("input_topic").value} -> '
            f'{self.get_parameter("output_topic").value}; line: '
            f'{self.get_parameter("line_metrics_topic").value}')

    # ------------------------------------------------------------- callbacks
    def _on_cmd(self, msg):
        self._last_cmd = msg
        self._last_cmd_stamp = time.monotonic()

    def _on_path(self, msg):
        if len(msg.poses) < 2:
            return
        a = msg.poses[0].pose.position
        b = msg.poses[-1].pose.position
        sig = (len(msg.poses), round(a.x, 3), round(a.y, 3), round(b.x, 3), round(b.y, 3))
        if sig != self._path_sig:
            self._path_sig = sig
            # 真的换了路径：补偿归零（与跟踪器同帧），弛豫状态一并清掉
            self._angle_acc = 0.0
            self._lat_acc = 0.0
            self._no_push_time = 0.0
            self._angle_hold_target = None

    def _on_tracking(self, msg):
        now_tracking = bool(msg.data)
        if now_tracking and not self._tracking_prev:
            # 新一段路径：累计补偿清零，跟踪器那边也会在同一时刻清
            self._angle_acc = 0.0
            self._lat_acc = 0.0
            self._stopped_time = 0.0     # 停车微推的静止计时重新开始
            self._no_push_time = 0.0
            self._angle_hold_target = None
        self._tracking_prev = now_tracking

    def _on_lines(self, msg):
        d = list(msg.data)
        if not d:
            return
        n = int(d[0])
        # 每线字段数（兼容三种）：
        #   9 = offset, angle, x_px, area, z_b, x_b, z_m, x_m, y_bottom_px（2026-11-28）
        #   8 = offset, angle, x_px, area, z_b, x_b, z_m, x_m
        #   4 = offset, angle, x_px, area（旧版，深度/可见段字段补 0）
        remaining = len(d) - 1
        if n > 0 and remaining == 9 * n:
            stride = 9
        elif n > 0 and remaining == 8 * n:
            stride = 8
        else:
            stride = 4
        pairs = []
        for i in range(min(n, remaining // stride)):
            base = 1 + stride * i
            if stride in (9, 8):
                y_bot = float(d[base + 8]) if stride == 9 else -1.0
                pairs.append((float(d[base]), float(d[base + 1]),
                              float(d[base + 4]), float(d[base + 5]),
                              float(d[base + 6]), float(d[base + 7]), y_bot))
            else:
                pairs.append((float(d[base]), float(d[base + 1]),
                              0.0, 0.0, 0.0, 0.0, -1.0))
        # distance 模式下底行 x 常常已经外推出画面（能"早看到"的正是这段），不能再用
        # ±1.0 的合理性门把它丢掉；放宽到 max_abs_offset_far，由反投影的有效性检查
        # （中间行必须落在画面内、横向距离在量程内）兜底。
        if self._use_distance_trigger():
            mx = float(self.get_parameter('max_abs_offset_far').value)
        else:
            mx = float(self.get_parameter('max_abs_offset').value)
        pairs = [p for p in pairs if abs(p[0]) <= mx]
        pairs.sort(key=lambda p: p[0])
        self._lines = pairs          # [(off, ang, z_b, x_b, z_m, x_m), ...] 按 x 排序
        self._lines_stamp = time.monotonic()

    def _on_metrics(self, msg):
        # [detected, offset_norm, angle_deg, x_at_ref_px, area_px, cx, cy]
        if len(msg.data) < 2:
            return
        self._line_detected = bool(msg.data[0] >= 0.5)
        if abs(float(msg.data[1])) > float(self.get_parameter('max_abs_offset').value):
            self._line_detected = False        # 画面外的外推值不可信
        self._line_offset = float(msg.data[1])
        self._line_stamp = time.monotonic()

    def _on_enable(self, msg):
        self._enable = bool(msg.data)
        self._enable_stamp = time.monotonic()

    def _on_segment(self, msg):
        self._segment = int(msg.data)
        self._segment_stamp = time.monotonic()

    def _effective_angle_hold_ratio(self):
        """当前 episode 的航向保留比例：先查 overrides，再回退默认值。"""
        r = float(self.get_parameter('angle_hold_ratio').value)
        text = str(self.get_parameter('angle_hold_ratio_overrides').value or '')
        seg = self._episode_segment
        if seg is not None:
            for part in text.split(','):
                part = part.strip()
                if not part:
                    continue
                sep = ':' if ':' in part else ('=' if '=' in part else '')
                if not sep:
                    continue
                k, v = part.split(sep, 1)
                try:
                    if int(k.strip()) == seg:
                        r = float(v)
                        break
                except ValueError:
                    continue
        return max(0.0, min(1.0, r))

    def _on_param_update(self, params):
        for p in params:
            if p.name in ('rate_hz',):
                self.get_logger().warn('rate_hz takes effect on restart')
        return SetParametersResult(successful=True)

    def _edge_limit(self):
        """信任带外沿（归一化 offset）：stop_offset 以内全幅，到 edge_stop_offset 半幅。"""
        full = float(self.get_parameter('stop_offset').value)
        return max(full, float(self.get_parameter('edge_stop_offset').value))

    def _use_distance_trigger(self):
        return str(self.get_parameter('lane_trigger_mode').value).lower() == 'distance'

    def _lateral_from_depth(self, z_b, x_b, z_m, x_m):
        """由相机系两点 (x 右 / z 前，米) 外推黄线在车位置的横向距离；无效返回 None。

        深度来自已配准到彩色的深度图（相机 depth_registration:=true），所以这是
        实测 3D，不再受 h/俯仰角/分辨率假设影响。只有单点时退回该点的 x。
        """
        if z_b <= 0.05 or z_b > 5.0 or abs(x_b) > 1.5:
            return None
        if z_m > z_b + 0.05 and abs(z_m - z_b) < 4.0 and abs(x_m) < 2.0:
            return x_b - (x_m - x_b) / (z_m - z_b) * z_b
        return x_b

    def _lateral_at_car(self, offset_norm, angle_deg):
        """黄线在**车当前位置**的横向距离 (m)，正 = 线在右侧；无法反投影返回 None。

        模型（2026-11-24 方法二）：相机光轴水平（俯仰 0，与雷达一致）、像元正方、
        参考行 = 图像底行。把底行和中间行（x 由拟合角度外推）分别投到地面：
            lat(y)  = 2·h·(x(y) − W/2) / (2y − H)
            k       = (H/2) / (y_m − H/2)        # 两行到相机的距离比
            lat_car = lat_b − (lat_m − lat_b)/(k − 1)
        焦距/视场角在推导里全部消掉，只需要 height/宽度/高度像素。
        有效性：中间行必须在地平线以下且落在画面内（线真的从那里经过），
        |lat_car| 不得超过 lat_max_m（超出视为外推噪声）。
        """
        h = float(self.get_parameter('cam_height_m').value)
        W = float(self.get_parameter('cam_img_width').value)
        H = float(self.get_parameter('cam_img_height').value)
        frac = float(self.get_parameter('cam_mid_row_frac').value)
        if h <= 0.0 or W < 10.0 or H < 10.0:
            return None
        yb = H - 1.0
        ym = frac * (H - 1.0)
        if ym <= 0.5 * H + 3.0 or ym >= yb - 1.0:
            return None
        xb = 0.5 * W + offset_norm * 0.5 * W
        xm = xb + math.tan(math.radians(angle_deg)) * (ym - yb)
        if not (0.0 <= xm <= W):      # 拟合线在中间行不在画面里 → 外推不可信
            return None

        def lat(x, y):
            den = 2.0 * y - H
            if den <= 1.0:
                return None
            return 2.0 * h * (x - 0.5 * W) / den

        lb = lat(xb, yb)
        lm = lat(xm, ym)
        if lb is None or lm is None:
            return None
        k = (0.5 * H) / (ym - 0.5 * H)
        if k <= 1.05:
            return None
        lc = lb - (lm - lb) / (k - 1.0)
        if abs(lc) > float(self.get_parameter('lat_max_m').value):
            return None
        return lc

    # ------------------------------------------------------------------ loop
    def _tick(self):
        now = time.monotonic()
        dt = max(1e-3, min(0.5, now - self._last_tick))
        self._last_tick = now

        enable_topic = str(self.get_parameter('enable_topic').value)
        gate_ok = True
        if enable_topic:
            gate_ok = (self._enable and
                       now - self._enable_stamp <= float(
                           self.get_parameter('enable_timeout_sec').value))

        no_input = (self._last_cmd is None or
                    now - self._last_cmd_stamp > self.get_parameter('input_timeout_sec').value)
        if no_input:
            self._bias = 0.0
            self.pub_active.publish(Bool(data=False))
            # 'zero' keeps the chassis watchdog fed; 'silent' leaves the output
            # topic free for other publishers (keyboard teleop).
            if str(self.get_parameter('stale_policy').value).lower() != 'silent':
                self.pub.publish(Twist())
            self._publish_status(False, 0.0, 0.0, gate_ok)
            self._write_log(now, False, gate_ok, False, -1.0, 0.0, None, None, None)
            return

        line_fresh = (now - self._line_stamp) <= self.get_parameter('line_timeout_sec').value
        offset = 0.0
        target = 0.0
        near_abs = None       # 最近一条线的 |offset|（可信带内才有值；停车微推/分段信任用）
        lat_m = None          # 最近一条线在车当前位置的横向距离 (m, 正=右; 距离模式用)
        use_dist = self._use_distance_trigger()
        mode = str(self.get_parameter('steer_mode').value).lower()
        detected_now = line_fresh and self._line_detected

        if mode == 'lane':
            lines_fresh = (now - self._lines_stamp) <= self.get_parameter('line_timeout_sec').value
            lane_err = None
            angle_err = None
            off_ctl = None          # 参与控制的无量纲横向量（offset 或 lat 换算值）
            full_lim = 0.0          # 超过它就只给 edge_gain
            m_per_unit = max(1e-6, float(self.get_parameter('cam_height_m').value) *
                             float(self.get_parameter('cam_img_width').value) /
                             max(1.0, float(self.get_parameter('cam_img_height').value)))
            if lines_fresh and self._lines:
                detected_now = True
                dead = float(self.get_parameter('offset_deadband').value)
                # 选线（2026-11-28）：旧的 min|offset| 等于「画面最居中的优先」——远处的碎片
                # （向消失点收拢）在画面上更靠近中心，于是永远压过近处那条线：实测 11-28 10:03
                # 轮 93.5% 的帧选中 offset≈0 的远段、56% 的帧 lat 无效、90% 的帧等于没纠
                # （保存的照片里近段 offset −0.65 / lat −0.40 被丢掉）。
                # 现在：先只留「可见段真正到达近场」的线（y_bottom ≥ near_row_frac·(H−1)），
                # 再在它们中间选最近的（y_bottom 最大）。一条都没到近场 → 不推（碎片不参与）；
                # near_row_frac<=0 或旧 8/4 字段消息（没有 y_bottom）→ 退回旧行为。
                near_row = float(self.get_parameter('near_line_row_frac').value)
                h_img = float(self.get_parameter('cam_img_height').value)
                near = None
                if near_row > 0.0 and any(p[6] >= 0.0 for p in self._lines):
                    y_min = near_row * (h_img - 1.0)
                    cand = [p for p in self._lines if p[6] >= y_min]
                    if cand:
                        near = max(cand, key=lambda p: p[6])
                else:
                    near = min(self._lines, key=lambda p: abs(p[0]))
                # 跨骑判据只用「底行 offset 合理」的线：distance 模式下放宽进来的远线
                # （底行外推 >1.0）不该参与，否则别处的线会让 straddle 误判成"在车道里"。
                span = float(self.get_parameter('max_abs_offset').value)
                n_left = sum(1 for p in self._lines if p[0] < -dead and abs(p[0]) <= span)
                n_right = sum(1 for p in self._lines if p[0] > dead and abs(p[0]) <= span)
                lat_m = None
                if near is not None:
                    x, ang = near[0], near[1]
                    if use_dist:
                        # 优先用深度反投影（实测 3D），没有可用深度再退回几何模型
                        lat_m = self._lateral_from_depth(*near[2:6])
                        if lat_m is None:
                            lat_m = self._lateral_at_car(x, ang)
                    if (bool(self.get_parameter('skip_when_straddling').value) and
                            n_left > 0 and n_right > 0):
                        # 左右两条线都在：车在车道内，不推
                        lane_err = None
                    elif use_dist:
                        # 距离模式：只认反投影出来的横向距离，不再用 offset_norm 的旧门。
                        # 反投影无效（线不在画面对应行/外推量程外）→ 不推。
                        if lat_m is not None and abs(lat_m) < float(
                                self.get_parameter('lat_max_m').value):
                            lane_err = -x
                            angle_err = ang - float(self.get_parameter('angle_zero_deg').value)
                            off_ctl = lat_m / m_per_unit      # 换算成与 lane_k 同量纲
                            full_lim = float(self.get_parameter('lat_full_m').value) / m_per_unit
                    elif abs(x) >= self._edge_limit():
                        # 线已滑到画面边缘：车已经在往外转，停止推
                        lane_err = None
                    else:
                        lane_err = -x
                        angle_err = ang - float(self.get_parameter('angle_zero_deg').value)
                        near_abs = abs(x)
                        off_ctl = x
                        full_lim = float(self.get_parameter('stop_offset').value)
            if lane_err is not None and off_ctl is not None:
                # lane_err > 0 = 线在画面左侧 → 往右打（负）；与老单线语义一致
                offset = -lane_err
                if self.get_parameter('invert_steer').value:
                    offset = -offset
                if self.get_parameter('invert_steer').value:
                    off_ctl = -off_ctl
                lateral_term = 0.0
                if abs(offset) > self.get_parameter('offset_deadband').value:
                    lateral_term = self.get_parameter('lane_k').value * off_ctl
                heading_term = 0.0
                if angle_err is not None:
                    heading_term = self.get_parameter('k_angle').value * angle_err
                target = lateral_term + heading_term
                # 分段信任：full_lim 以外（到外沿以内）只给半幅
                if abs(off_ctl) >= full_lim:
                    target *= float(self.get_parameter('edge_gain').value)
                # 横向额度用完：不再同向推
                cap = float(self.get_parameter('lane_max_offset_m').value)
                if abs(self._lat_acc) >= cap - 1e-3 and self._lat_acc * target > 0.0:
                    target = 0.0
                lim = self.get_parameter('max_bias_angular').value
                target = max(-lim, min(lim, target))
                if abs(target) <= 1e-3:
                    target = 0.0
        elif line_fresh and self._line_detected:
            offset = max(-1.0, min(1.0, self._line_offset))
            if self.get_parameter('invert_steer').value:
                offset = -offset
            near_abs = abs(offset)
            # 分段信任：stop_offset 以内全幅，[stop_offset, edge_stop_offset) 半幅，
            # 再往外不推（老 line 模式也吃同一套规则）。
            if (near_abs > self.get_parameter('offset_deadband').value and
                    near_abs < self._edge_limit()):
                target = self.get_parameter('k_offset').value * offset
                if near_abs >= float(self.get_parameter('stop_offset').value):
                    target *= float(self.get_parameter('edge_gain').value)
                lim = self.get_parameter('max_bias_angular').value
                target = max(-lim, min(lim, target))

        # ---- 单次介入的转角预算 ----
        if detected_now:
            if not self._in_episode:
                self._in_episode = True
                self._episode_turn = 0.0
            self._episode_lost = 0.0
        elif self._in_episode:
            self._episode_lost += dt
            if self._episode_lost > 0.5:
                self._in_episode = False
                self._episode_turn = 0.0
        lim_turn = math.radians(float(self.get_parameter('max_turn_deg_per_episode').value))
        if (self._in_episode and lim_turn > 0.0 and
                abs(self._episode_turn) >= lim_turn and self._episode_turn * target > 0.0):
            target = 0.0

        if not gate_ok:
            target = 0.0

        out = copy.deepcopy(self._last_cmd)
        vx_now = abs(float(out.linear.x))
        stopped = vx_now < float(self.get_parameter('min_moving_vx').value)
        if stopped:
            # Do not trigger the chassis pure-rotation branch from a standing start.
            self._moving_time = 0.0
            self._stopped_time += dt
        else:
            self._stopped_time = 0.0
            self._moving_time += dt
        allow_inplace = bool(self.get_parameter('allow_in_place_avoidance').value)
        if stopped and not allow_inplace:
            # 停车微推：只在「线就在车头正前方」且「没有其他转向指令」时开一个很小的口子，
            # 其余停车场景照旧不介入（避免和跟踪器的原地转抢）。
            if use_dist:
                close_lim = float(self.get_parameter('inplace_close_lat_m').value)
                close_ok = (close_lim > 0.0 and lat_m is not None and
                            abs(lat_m) <= close_lim)
            else:
                close_lim = float(self.get_parameter('inplace_close_offset').value)
                close_ok = (close_lim > 0.0 and near_abs is not None and
                            near_abs <= close_lim)
            micro = (close_ok and
                     abs(float(out.angular.z)) < 0.02 and
                     self._stopped_time >= float(
                         self.get_parameter('inplace_arm_delay_sec').value))
            if micro:
                lim_i = float(self.get_parameter('inplace_max_bias').value)
                target = max(-lim_i, min(lim_i, target))
            else:
                target = 0.0
        # 刚起步（含原地转结束）的 settle 期内不介入（只约束行进中介入）
        if not stopped and self._moving_time < float(self.get_parameter('arm_delay_sec').value):
            target = 0.0

        tau = float(self.get_parameter('bias_tau_sec').value)
        if tau > 0.0:
            alpha = 1.0 - pow(2.718281828, -dt / tau)
            self._bias += (target - self._bias) * alpha
        else:
            self._bias = target

        max_out = float(self.get_parameter('max_output_angular').value)
        out.angular.z = max(-max_out, min(max_out, out.angular.z + self._bias))

        gain = float(self.get_parameter('linear_slowdown_gain').value)
        if gain > 0.0:
            out.linear.x *= max(0.0, 1.0 - gain * abs(offset))

        active = abs(self._bias) > 1e-3
        # 新 episode 开始时锁存段号：弛豫目标锁定在后面的 inactive 阶段，
        # 那时门控可能已经关闭（segment=0），所以必须在这里记。
        if active and not self._was_active and self._segment > 0:
            self._episode_segment = self._segment
        # 累计「实际加进去的」修正量（不是目标值：底盘还有平滑，目标≠实际）
        # 2026-11-30 用户要求：**只在真的在出力（active）时记账**。原来的门是 |applied|>1e-4，
        # 低通衰减的尾巴（1e-4~1e-3）也会进来；而 lat_acc 的积分乘的是"保持的 angle_acc"，
        # 于是车带着 5~19° 的保持偏航直行时 lat_acc 会以 0.04~0.1 m/s 虚增
        # （15:15 轮 2 分钟从 −0.1 涨到 −2.0，实际位移只有约 1 m），提前把"横向额度"用光，
        # 之后看到黄线也不推。现在只有出力那几秒计入，账本≈真实推力造成的位移。
        if self._last_cmd is not None:
            applied = float(out.angular.z) - float(self._last_cmd.angular.z)
            if active and abs(applied) > 1e-4:
                self._angle_acc += applied * dt
                self._episode_turn += applied * dt
                # 横向位移只在“正在被避让拧”的时候积分；角度冻结后车是平行偏移行驶，
                # 偏移量不再增加（否则会一直累加，和实际不符）。
                self._lat_acc += float(out.linear.x) * math.sin(self._angle_acc) * dt
                cap = float(self.get_parameter('lane_max_offset_m').value)
                self._lat_acc = max(-cap, min(cap, self._lat_acc))
        # 补偿弛豫（2026-11-24）：避让不再出力（线离开视野 / 落到信任带外 / 车停下）持续
        # angle_decay_after_sec 后，angle_acc 按 τ 回 0 —— 让跟踪器把车头恢复成与路径平行，
        # 不再永久背着 3~9° 的歪航向。lat_acc **保留**：已经形成的横向偏移不被拉回去
        # （否则线还在旁边时会被拉回来再推一次，形成来回摆）。
        if active:
            self._no_push_time = 0.0
            self._angle_hold_target = None   # 又开始出力 → 目标重新锁定
        else:
            self._no_push_time += dt
        tau_decay = float(self.get_parameter('angle_decay_tau_sec').value)
        if (tau_decay > 0.0 and self._no_push_time >= float(
                self.get_parameter('angle_decay_after_sec').value)):
            if self._angle_hold_target is None:
                # 开始弛豫的那一刻锁定目标：按 episode 段号查 overrides（第3段=1.0，
                # 其余段=0.5，0=完全回正）。
                r = self._effective_angle_hold_ratio()
                self._angle_hold_target = self._angle_acc * r
                if abs(self._angle_acc) > 1e-4:
                    self.get_logger().info(
                        f'angle_hold 锁定: segment={self._episode_segment} ratio={r:.2f} '
                        f'target={self._angle_hold_target:+.3f} rad')
            hold = self._angle_hold_target
            self._angle_acc = hold + (self._angle_acc - hold) * math.exp(-dt / tau_decay)
            if abs(self._angle_acc - hold) < 1e-4:
                self._angle_acc = hold
        self.pub_applied.publish(Float32MultiArray(
            data=[float(self._angle_acc), float(self._lat_acc), 1.0 if active else 0.0]))
        self.pub.publish(out)
        self.pub_active.publish(Bool(data=active))
        self._publish_status(active, offset, out.angular.z, gate_ok)
        if active != self._was_active:
            if active:
                self.get_logger().info(
                    f'黄线排斥生效: offset={offset:+.2f} bias={self._bias:+.3f} rad/s')
            else:
                self.get_logger().info('黄线排斥结束')
            self._was_active = active
        line_age = (now - self._line_stamp) if self._line_stamp else -1.0
        self._write_log(now, active, gate_ok, detected_now,
                        line_age, offset, self._last_cmd, out, lat_m)

    # --------------------------------------------------------------- logging
    def _publish_status(self, active, offset, out_wz, gate_ok):
        msg = Float32MultiArray()
        msg.data = [float(active), float(self._line_detected), float(offset),
                    float(self._bias), float(out_wz), float(gate_ok)]
        self.pub_status.publish(msg)

    def _open_log(self):
        log_dir = self.get_parameter('log_dir').value
        try:
            os.makedirs(log_dir, exist_ok=True)
            path = os.path.join(log_dir, time.strftime('yellow_line_avoid_%Y%m%d_%H%M%S.csv'))
            self._log_file = open(path, 'w', newline='')
            self._log = csv.writer(self._log_file)
            self._log.writerow([
                'wall_ts', 'elapsed', 'active', 'gate', 'line_detected', 'line_age',
                'offset_norm', 'bias_wz', 'in_vx', 'in_wz', 'out_vx', 'out_wz',
                'angle_acc_rad', 'lat_acc_m', 'episode_turn_deg', 'lat_m'])
            self._log_path = path
            self.get_logger().info(f'黄线排斥日志: {path}')
        except OSError as exc:
            self.get_logger().warn(f'cannot open avoid log: {exc}')
            self._log_file = None
            self._log = None

    def _write_log(self, now, active, gate_ok, detected, line_age, offset,
                   in_cmd, out_cmd, lat_m=None):
        if self._log is None:
            return
        rate = float(self.get_parameter('log_rate_hz').value)
        if rate > 0.0 and now - self._log_last < 1.0 / rate:
            return
        self._log_last = now
        ts = time.strftime('%H:%M:%S') + f'.{int((time.time() % 1.0) * 1000):03d}'
        try:
            self._log.writerow([
                ts, f'{now - self._start_time:.3f}', int(active), int(bool(gate_ok)),
                int(bool(detected)),
                f'{line_age:.3f}' if line_age >= 0 else '',
                f'{offset:+.3f}',
                f'{self._bias:+.3f}',
                f'{in_cmd.linear.x:+.3f}' if in_cmd is not None else '',
                f'{in_cmd.angular.z:+.3f}' if in_cmd is not None else '',
                f'{out_cmd.linear.x:+.3f}' if out_cmd is not None else '',
                f'{out_cmd.angular.z:+.3f}' if out_cmd is not None else '',
                f'{self._angle_acc:+.4f}',
                f'{self._lat_acc:+.4f}',
                f'{math.degrees(self._episode_turn):+.2f}',
                f'{lat_m:+.3f}' if lat_m is not None else '',
            ])
            self._log_rows += 1
            if self._log_rows % 20 == 0:
                self._log_file.flush()
                if not self._log_file:
                    raise OSError("flush failed")
        except Exception as exc:  # noqa: BLE001 - 磁盘满/编码等任何日志错误都不能拖垮控制
            # 2026-12-05 实测：磁盘满 (Errno 28) 时 writerow 抛 OSError，
            # 未捕获导致整个节点 exit 1，/cmd_vel 断流、车停住。
            # 日志只是诊断，失败就关闭记录，控制继续跑。
            self.get_logger().error(f"黄线日志写入失败，停止记录: {exc}")
            try:
                self.close_log()
            except Exception:
                self._log_file = None
                self._log = None

    def close_log(self):
        if self._log_file is not None:
            try:
                self._log_file.flush()
                self._log_file.close()
            except OSError:
                pass
            self._log_file = None
            self._log = None


def main(args=None):
    import faulthandler
    import traceback
    from rclpy.executors import ExternalShutdownException

    crash_path = '/tmp/yellow_line_avoid_crash.log'
    crash_file = None
    try:
        crash_file = open(crash_path, 'a')
        faulthandler.enable(file=crash_file)
    except OSError:
        # 磁盘满时连 /tmp 都可能写不了；不影响控制，只是没有 crash log。
        crash_file = None

    rclpy.init(args=args)
    node = YellowLineAvoidNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # 正常 Ctrl-C / SIGTERM 不算崩溃，不写 crash log
        pass
    except BaseException:
        # 2026-12-05 磁盘满导致节点静默退出；把 traceback 落盘，下一次能直接看到原因。
        traceback.print_exc(file=crash_file)
        if crash_file is not None:
            crash_file.flush()
        raise
    finally:
        node.close_log()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        faulthandler.disable()
        if crash_file is not None:
            crash_file.close()


if __name__ == '__main__':
    main()
