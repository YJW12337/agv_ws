#!/usr/bin/env python3
"""BEVPlace odom 输入探针 —— 车动起来后，看「喂给 BEVPlace 的 odom」跟实际运动一不一致。

为什么单独做这个探针
--------------------
BEVPlace/verifier 判跳变门时用的是 `odom_t_lidar`，也就是它在**点云 stamp 时刻**查到的
`odom -> imu_link`（查不到就静默回退用「最新 TF」，见 verifier 的
use_latest_tf_on_extrapolation）。这个量由「轮速 odom 节点 → TF 链 → tf_buffer」好几跳组成，
任何一跳出问题（odom 不更新、TF 断链、时间戳对不上、被回退成最新 TF、odom 被重置归零），
最终都表现为「候选看着跳了 3.7m/102°」，而 verifier 的日志只给差值、给不出中间过程。

本探针把这些中间量全部按时间写进 CSV：

  * `/odom`（轮速原始 odom）：位姿、stamp 与墙上时间的差、累计位移/转角
  * TF `odom->base_footprint`、`odom->imu_link`、`map->odom`、总线推出的 `map->base`
  * `/odom` 消息位姿 与 TF `odom->base_footprint` 的差（两者不一致 = 两个源在抢 odom）
  * 每帧定位点云：stamp 年龄、能否按 stamp 精确查到 TF、是否回退成最新 TF、
    **该帧实际会用的 odom_t_lidar**、它与「最新 TF」的差（= 时间错位造出来的假跳变）
  * 相邻两帧 odom_t_lidar 之间的位移/转角（车在动而这里不动 = odom 输入断了；
    这里瞬间跳一大截 = odom 被重置）
  * verifier / bevplace 的状态字符串（accept/reject 与 jump 值）

用法（不用编译，直接 python3 跑；另开一个终端）：
    source install/setup.bash
    python3 src/fastlio_nav2_localization/scripts/bevplace_odom_probe.py \
        --ros-args -p output_dir:=/home/yu/cleaner/diagnostics/odom_probe_X

跑完后看 <output_dir>/odom_probe.csv，或直接看终端里每 5 秒一行的小结。
"""

from __future__ import annotations

import math
import os
import sys
import time
from datetime import datetime
from typing import Dict, List, Optional

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
import tf2_ros


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_deg(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


class BevplaceOdomProbe(Node):
    def __init__(self) -> None:
        super().__init__("bevplace_odom_probe")

        self.declare_parameter("output_dir", os.path.expanduser("~/cleaner/diagnostics"))
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cloud_topic", "/cloud_registered_imu_raw")
        self.declare_parameter("source_cloud_topic", "/fastlio_nav2/bevplace/source_cloud")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("lidar_frame", "imu_link")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("rate_hz", 1.0)
        self.declare_parameter("tf_lookup_timeout_sec", 0.05)
        self.declare_parameter(
            "status_topics",
            [
                "/fastlio_nav2/bevplace/verifier/status",
                "/fastlio_nav2/bevplace/status",
                "/fastlio_nav2/bevplace/local_tracking/status",
            ],
        )
        # 相邻云帧之间 odom 位移/转角超过这些值就标注（可能是 odom 重置或输入断开）。
        self.declare_parameter("cloud_step_jump_m", 1.0)
        self.declare_parameter("cloud_step_jump_deg", 30.0)
        # 每行小结打到终端的频率（行数）。
        self.declare_parameter("print_every_rows", 5)

        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.cloud_topic = str(self.get_parameter("cloud_topic").value)
        self.source_cloud_topic = str(self.get_parameter("source_cloud_topic").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.lidar_frame = str(self.get_parameter("lidar_frame").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.tf_lookup_timeout_sec = float(self.get_parameter("tf_lookup_timeout_sec").value)
        self.status_topics = [
            str(item) for item in self.get_parameter("status_topics").value if str(item)
        ]
        self.cloud_step_jump_m = float(self.get_parameter("cloud_step_jump_m").value)
        self.cloud_step_jump_deg = float(self.get_parameter("cloud_step_jump_deg").value)
        self.print_every_rows = int(self.get_parameter("print_every_rows").value)
        rate_hz = float(self.get_parameter("rate_hz").value)
        if rate_hz <= 0.0:
            raise ValueError("rate_hz 必须大于 0")
        self.period_sec = 1.0 / rate_hz

        output_dir = os.path.expanduser(str(self.get_parameter("output_dir").value))
        os.makedirs(output_dir, exist_ok=True)
        self.csv_path = os.path.join(output_dir, "odom_probe.csv")
        self.header = [
            "wall_time", "wall_epoch",
            "odom_x", "odom_y", "odom_yaw_deg", "odom_msg_age_sec", "odom_travel_m", "odom_turn_deg",
            "odom_pub_count", "tf_pub_count",
            "tf_odom_base_x", "tf_odom_base_y", "tf_odom_base_yaw_deg", "tf_odom_base_ok",
            "tf_odom_lidar_x", "tf_odom_lidar_y", "tf_odom_lidar_yaw_deg", "tf_odom_lidar_ok",
            "map_odom_x", "map_odom_y", "map_odom_yaw_deg", "map_odom_ok",
            "map_base_x", "map_base_y", "map_base_yaw_deg",
            "odom_vs_tf_dxy_m", "odom_vs_tf_dyaw_deg",
            "cloud_age_sec", "cloud_points", "cloud_frame",
            "cloud_lookup_ok", "cloud_lookup_extrapolated",
            "cloud_odom_x", "cloud_odom_y", "cloud_odom_yaw_deg",
            "cloud_vs_latest_dxy_m", "cloud_vs_latest_dyaw_deg",
            "cloud_step_dxy_m", "cloud_step_dyaw_deg", "cloud_step_count",
            "cloud_stamp_minus_odom_stamp_sec", "cloud_stamp_vs_wall_sec",
            "srccloud_age_sec", "srccloud_points", "srccloud_stamp_vs_wall_sec",
            "srccloud_step_odom_dxy_m", "srccloud_step_odom_dyaw_deg",
            "verifier_latency_sec", "verifier_latency_odom_dxy_m", "verifier_latency_odom_dyaw_deg",
            "verifier_status", "note",
        ]
        self.csv_file = open(self.csv_path, "w", encoding="utf-8")
        self.csv_file.write(",".join(self.header) + "\n")
        self.csv_file.flush()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        odom_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        cloud_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, odom_qos)
        self.create_subscription(PointCloud2, self.cloud_topic, self.cloud_callback, cloud_qos)
        self.create_subscription(
            PointCloud2, self.source_cloud_topic, self.source_cloud_callback, cloud_qos)
        self.status_subs = [
            self.create_subscription(String, topic, self.status_callback, 10)
            for topic in self.status_topics
        ]

        self.odom: Optional[Dict[str, float]] = None
        self.odom_first: Optional[Dict[str, float]] = None
        self.odom_prev_sample: Optional[Dict[str, float]] = None
        self.cloud: Optional[Dict[str, float]] = None
        self.cloud_prev: Optional[Dict[str, float]] = None
        self.cloud_steps = 0
        self.cloud_extrapolations = 0
        self.cloud_count = 0
        # 源点云（bevplace 真正发给 verifier 的那份）与 odom 的时序关系：
        # 「源点云发布 → verifier 出结论」这段时间里车走了多少，就是时序不对齐造出的假跳变。
        self.srccloud: Optional[Dict[str, float]] = None
        self.srccloud_prev_odom: Optional[Dict[str, float]] = None
        self.srccloud_step_dxy = float("nan")
        self.srccloud_step_dyaw = float("nan")
        self.verifier_latency_sec = float("nan")
        self.verifier_latency_dxy = float("nan")
        self.verifier_latency_dyaw = float("nan")
        self.verifier_status = ""
        self.notes_last = ""
        self.row_count = 0
        self.odom_count = 0
        self.status_count = 0

        self.get_logger().info(
            f"BEVPlace odom 探针启动：odom={self.odom_topic} cloud={self.cloud_topic} → {self.csv_path}"
        )
        self.summary("启动")
        self.timer = self.create_timer(self.period_sec, self.tick)

    # ---------------- 订阅回调 ----------------

    def odom_callback(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        sample = {
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            "yaw_deg": math.degrees(yaw_from_quaternion(
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)),
            "stamp": float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
            "wall": time.time(),
        }
        self.odom = sample
        self.odom_count += 1
        if self.odom_first is None:
            self.odom_first = sample

    def source_cloud_callback(self, msg: PointCloud2) -> None:
        """bevplace 实际发给 verifier 的源点云：记它的到达时刻和当时的 odom 位姿。"""
        now_wall = time.time()
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        odom = self.odom
        self.srccloud_step_dxy = float("nan")
        self.srccloud_step_dyaw = float("nan")
        if odom is not None and self.srccloud_prev_odom is not None:
            self.srccloud_step_dxy = math.hypot(
                odom["x"] - self.srccloud_prev_odom["x"], odom["y"] - self.srccloud_prev_odom["y"])
            self.srccloud_step_dyaw = normalize_deg(
                odom["yaw_deg"] - self.srccloud_prev_odom["yaw_deg"])
        self.srccloud = {
            "wall": now_wall,
            "stamp": stamp_sec,
            "points": float(msg.width * msg.height),
            "odom": dict(odom) if odom is not None else None,
        }
        if odom is not None:
            self.srccloud_prev_odom = dict(odom)

    def status_callback(self, msg: String) -> None:
        self.verifier_status = msg.data.replace(",", ";").strip()
        self.status_count += 1
        # 只在 verifier 状态上算时序滞后：源点云发布 → 判定完成，这段墙钟时间里
        # odom 走了多少，就是「用哪个时刻的 odom 去配准」不确定所引入的误差量级。
        if self.status_topics and msg.data and self.srccloud is not None and self.odom is not None:
            odom_at_src = self.srccloud["odom"]
            if odom_at_src is not None:
                self.verifier_latency_sec = time.time() - self.srccloud["wall"]
                self.verifier_latency_dxy = math.hypot(
                    self.odom["x"] - odom_at_src["x"], self.odom["y"] - odom_at_src["y"])
                self.verifier_latency_dyaw = normalize_deg(
                    self.odom["yaw_deg"] - odom_at_src["yaw_deg"])
                if self.verifier_latency_dxy > 0.30 or abs(self.verifier_latency_dyaw) > 10.0:
                    print(
                        f"[odom探针] verifier 判定滞后 {self.verifier_latency_sec:.2f}s，"
                        f"这期间车动了 {self.verifier_latency_dxy:.2f}m/"
                        f"{self.verifier_latency_dyaw:.1f}° —— 这段时间的 odom 差异会直接进 jump 值",
                        file=sys.stderr, flush=True)

    def cloud_callback(self, msg: PointCloud2) -> None:
        now_wall = time.time()
        self.cloud_count += 1
        frame = msg.header.frame_id or self.lidar_frame
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        cloud_stamp = Time.from_msg(msg.header.stamp)

        exact_ok, exact = self.lookup(self.odom_frame, frame, cloud_stamp)
        latest_ok, latest = self.lookup(self.odom_frame, frame, Time())

        if exact_ok:
            used = exact
            extrapolated = 0.0
        elif latest_ok:
            used = latest
            extrapolated = 1.0
            self.cloud_extrapolations += 1
        else:
            used = None
            extrapolated = -1.0

        vs_dxy = float("nan")
        vs_dyaw = float("nan")
        if exact_ok and latest_ok:
            vs_dxy = math.hypot(exact["x"] - latest["x"], exact["y"] - latest["y"])
            vs_dyaw = normalize_deg(exact["yaw_deg"] - latest["yaw_deg"])

        step_dxy = float("nan")
        step_dyaw = float("nan")
        jumped = False
        if used is not None and self.cloud_prev is not None:
            step_dxy = math.hypot(used["x"] - self.cloud_prev["x"], used["y"] - self.cloud_prev["y"])
            step_dyaw = normalize_deg(used["yaw_deg"] - self.cloud_prev["yaw_deg"])
            if step_dxy > self.cloud_step_jump_m or abs(step_dyaw) > self.cloud_step_jump_deg:
                jumped = True
                self.cloud_steps += 1

        stamp_minus_odom = float("nan")
        if self.odom is not None and stamp_sec > 1e6:
            stamp_minus_odom = stamp_sec - self.odom["stamp"]

        note = ""
        if extrapolated > 0:
            note = "该帧TF按stamp查不到，回退用最新TF"
        elif extrapolated < 0:
            note = "该帧TF完全查不到（odom->lidar 断链）"
        if jumped:
            note = (note + "；" if note else "") + (
                f"相邻云帧odom跳变 dxy={step_dxy:.2f}m dyaw={step_dyaw:.1f}°"
            )

        self.cloud = {
            "wall": now_wall,
            "stamp": stamp_sec,
            "points": float(msg.width * msg.height),
            "frame": frame,
            "x": float("nan") if used is None else used["x"],
            "y": float("nan") if used is None else used["y"],
            "yaw_deg": float("nan") if used is None else used["yaw_deg"],
            "exact_ok": 1.0 if exact_ok else 0.0,
            "extrapolated": extrapolated,
            "vs_dxy": vs_dxy,
            "vs_dyaw": vs_dyaw,
            "step_dxy": step_dxy,
            "step_dyaw": step_dyaw,
            "stamp_minus_odom": stamp_minus_odom,
            "stamp_vs_wall": stamp_sec - now_wall if stamp_sec > 1e6 else float("nan"),
            "note": note,
        }
        if used is not None:
            self.cloud_prev = used

    # ---------------- TF ----------------

    def lookup(self, target: str, source: str, stamp: Time):
        try:
            tf = self.tf_buffer.lookup_transform(
                target, source, stamp,
                Duration(seconds=self.tf_lookup_timeout_sec))
        except Exception:  # noqa: BLE001 —— 缺 TF 是常态，不能中断采样
            return False, None
        translation = tf.transform.translation
        rotation = tf.transform.rotation
        return True, {
            "x": float(translation.x),
            "y": float(translation.y),
            "yaw_deg": math.degrees(
                yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)),
        }

    @staticmethod
    def fmt(value: float, digits: int = 3) -> str:
        if value is None or (isinstance(value, float) and math.isnan(value)):
            return ""
        return f"{value:.{digits}f}"

    # ---------------- 周期采样 ----------------

    def tick(self) -> None:
        try:
            self.sample_once()
        except Exception as error:  # noqa: BLE001 —— 探针绝不能把节点带崩
            self.get_logger().warn(f"探针采样异常（已跳过本次）：{error}")

    def sample_once(self) -> None:
        now_wall = time.time()
        wall_time = datetime.fromtimestamp(now_wall).strftime("%Y-%m-%d_%H:%M:%S.%f")[:-3]

        odom = self.odom
        if odom is None:
            odom_x = odom_y = odom_yaw = odom_age = float("nan")
            travel = turn = float("nan")
        else:
            odom_x, odom_y, odom_yaw = odom["x"], odom["y"], odom["yaw_deg"]
            odom_age = now_wall - odom["wall"]
            if self.odom_first is not None:
                travel = math.hypot(odom_x - self.odom_first["x"], odom_y - self.odom_first["y"])
                turn = normalize_deg(odom_yaw - self.odom_first["yaw_deg"])
            else:
                travel = turn = float("nan")

        notes: List[str] = []
        if odom is None:
            notes.append("还没收到 /odom")
        elif odom_age > 1.0:
            notes.append(f"/odom 已 {odom_age:.1f}s 没更新")

        base_ok, base = self.lookup(self.odom_frame, self.base_frame, Time())
        lidar_ok, lidar = self.lookup(self.odom_frame, self.lidar_frame, Time())
        map_odom_ok, map_odom = self.lookup(self.map_frame, self.odom_frame, Time())

        def value(ok: bool, item: Optional[Dict[str, float]], key: str) -> float:
            return float(item[key]) if (ok and item is not None) else float("nan")

        # /odom 消息与 odom->base TF 应当一致；不一致说明有两个源在抢同一条链。
        if odom is not None and base_ok and base is not None:
            odom_vs_tf_dxy = math.hypot(odom_x - base["x"], odom_y - base["y"])
            odom_vs_tf_dyaw = normalize_deg(odom_yaw - base["yaw_deg"])
            if odom_vs_tf_dxy > 0.05 or abs(odom_vs_tf_dyaw) > 3.0:
                notes.append(
                    f"/odom 与 TF odom->base 不一致 dxy={odom_vs_tf_dxy:.2f}m "
                    f"dyaw={odom_vs_tf_dyaw:.1f}°")
        else:
            odom_vs_tf_dxy = odom_vs_tf_dyaw = float("nan")

        map_base_x = map_base_y = map_base_yaw = float("nan")
        if map_odom_ok and base_ok and map_odom is not None and base is not None:
            # 只用 yaw 复合（平面），得到 RViz 里显示的车位姿。
            total_yaw = math.radians(map_odom["yaw_deg"] + base["yaw_deg"])
            map_base_x = map_odom["x"] + math.cos(math.radians(map_odom["yaw_deg"])) * base["x"] \
                - math.sin(math.radians(map_odom["yaw_deg"])) * base["y"]
            map_base_y = map_odom["y"] + math.sin(math.radians(map_odom["yaw_deg"])) * base["x"] \
                + math.cos(math.radians(map_odom["yaw_deg"])) * base["y"]
            map_base_yaw = normalize_deg(math.degrees(total_yaw))

        cloud = self.cloud
        if cloud is None:
            notes.append(f"还没收到定位点云 {self.cloud_topic}")
            # 与「有云帧」分支保持同样列数，否则 CSV 会串列。
            cloud_cols = [float("nan")] * 12
            cloud_age = float("nan")
            cloud_points = float("nan")
            cloud_frame = ""
        else:
            cloud_age = now_wall - cloud["wall"]
            cloud_points = cloud["points"]
            cloud_frame = cloud["frame"]
            cloud_cols = [
                cloud["exact_ok"], cloud["extrapolated"],
                cloud["x"], cloud["y"], cloud["yaw_deg"],
                cloud["vs_dxy"], cloud["vs_dyaw"],
                cloud["step_dxy"], cloud["step_dyaw"], float(self.cloud_steps),
                cloud["stamp_minus_odom"], cloud["stamp_vs_wall"],
            ]
            if cloud["note"]:
                notes.append(cloud["note"])
            if cloud_age > 2.0:
                notes.append(f"点云已 {cloud_age:.1f}s 没有新帧")
            if not math.isnan(cloud["vs_dxy"]) and cloud["vs_dxy"] > 0.5:
                notes.append(
                    f"该帧『按stamp的odom』与『最新odom』差 {cloud['vs_dxy']:.2f}m/"
                    f"{cloud['vs_dyaw']:.1f}°（时间错位）")

        note_text = "；".join(notes)
        row = [
            wall_time, f"{now_wall:.3f}",
            f"{odom_x:.3f}", f"{odom_y:.3f}", f"{odom_yaw:.2f}",
            f"{odom_age:.3f}" if not math.isnan(odom_age) else "",
            f"{travel:.3f}" if not math.isnan(travel) else "",
            f"{turn:.1f}" if not math.isnan(turn) else "",
            str(self.count_publishers(self.odom_topic)), str(self.count_publishers("/tf")),
            f"{value(base_ok, base, 'x'):.3f}", f"{value(base_ok, base, 'y'):.3f}",
            f"{value(base_ok, base, 'yaw_deg'):.2f}", "1" if base_ok else "0",
            f"{value(lidar_ok, lidar, 'x'):.3f}", f"{value(lidar_ok, lidar, 'y'):.3f}",
            f"{value(lidar_ok, lidar, 'yaw_deg'):.2f}", "1" if lidar_ok else "0",
            f"{value(map_odom_ok, map_odom, 'x'):.3f}", f"{value(map_odom_ok, map_odom, 'y'):.3f}",
            f"{value(map_odom_ok, map_odom, 'yaw_deg'):.2f}", "1" if map_odom_ok else "0",
            f"{map_base_x:.3f}" if not math.isnan(map_base_x) else "",
            f"{map_base_y:.3f}" if not math.isnan(map_base_y) else "",
            f"{map_base_yaw:.2f}" if not math.isnan(map_base_yaw) else "",
            f"{odom_vs_tf_dxy:.3f}" if not math.isnan(odom_vs_tf_dxy) else "",
            f"{odom_vs_tf_dyaw:.2f}" if not math.isnan(odom_vs_tf_dyaw) else "",
            f"{cloud_age:.3f}", f"{cloud_points:.0f}" if not math.isnan(cloud_points) else cloud_frame,
            cloud_frame,
        ] + [f"{item:.3f}" if isinstance(item, float) else item for item in cloud_cols] + [
            f"{now_wall - self.srccloud['wall']:.3f}" if self.srccloud is not None else "",
            f"{self.srccloud['points']:.0f}" if self.srccloud is not None else "",
            (f"{self.srccloud['stamp'] - self.srccloud['wall']:.3f}"
             if self.srccloud is not None and self.srccloud["stamp"] > 1e6 else ""),
            self.fmt(self.srccloud_step_dxy), self.fmt(self.srccloud_step_dyaw),
            self.fmt(self.verifier_latency_sec, 3), self.fmt(self.verifier_latency_dxy),
            self.fmt(self.verifier_latency_dyaw, 2),
            self.verifier_status, note_text.replace(",", ";"),
        ]
        self.csv_file.write(",".join(row) + "\n")
        self.csv_file.flush()
        self.row_count += 1
        self.notes_last = note_text

        if self.print_every_rows > 0 and self.row_count % self.print_every_rows == 0:
            self.summary("运行中")

    def summary(self, tag: str) -> None:
        parts = [f"[odom探针|{tag}] 行={self.row_count}"]
        if self.odom is not None:
            travel = float("nan")
            turn = float("nan")
            if self.odom_first is not None:
                travel = math.hypot(self.odom["x"] - self.odom_first["x"],
                                    self.odom["y"] - self.odom_first["y"])
                turn = normalize_deg(self.odom["yaw_deg"] - self.odom_first["yaw_deg"])
            age = time.time() - self.odom["wall"]
            parts.append(
                f"轮速odom: 累计{travel:.2f}m/{turn:.1f}° 最新({self.odom['x']:.2f},"
                f"{self.odom['y']:.2f},{self.odom['yaw_deg']:.1f}°) age={age:.2f}s")
        else:
            parts.append("轮速odom: 未收到")
        if self.cloud is not None:
            cloud = self.cloud
            parts.append(
                f"bevplace输入odom: ({cloud['x']:.2f},{cloud['y']:.2f},{cloud['yaw_deg']:.1f}°) "
                f"点数={cloud['points']:.0f} 外推={self.cloud_extrapolations}/{self.cloud_count} "
                f"帧间步进={cloud['step_dxy']:.2f}m/{cloud['step_dyaw']:.1f}° "
                f"stamp滞后={cloud['stamp_vs_wall']:.1f}s")
        if self.srccloud is not None:
            parts.append(
                f"源点云age={time.time() - self.srccloud['wall']:.2f}s "
                f"单轮odom走={self.fmt(self.srccloud_step_dxy, 2)}m/"
                f"{self.fmt(self.srccloud_step_dyaw, 1)}° "
                f"verifier滞后={self.fmt(self.verifier_latency_sec, 2)}s "
                f"期间位移={self.fmt(self.verifier_latency_dxy, 2)}m/"
                f"{self.fmt(self.verifier_latency_dyaw, 1)}°")
        if self.notes_last:
            parts.append("注意: " + self.notes_last)
        print(" | ".join(parts), file=sys.stderr, flush=True)

    def destroy_node(self) -> bool:
        try:
            self.summary("结束")
            print(f"[odom探针] 数据见 {self.csv_path}", file=sys.stderr, flush=True)
            self.csv_file.flush()
            self.csv_file.close()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node: Optional[BevplaceOdomProbe] = None
    try:
        node = BevplaceOdomProbe()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
