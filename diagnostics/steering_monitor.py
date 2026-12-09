#!/usr/bin/env python3
"""底盘转向链监视器 —— 定位「突然剧烈转向」是从哪一级信号先跳的。

信号链（从上到下，正好是这次要查的每一级）：
  path_follower 算 wz ──► /cmd_vel ──► imu_republish 运动门控 ──► /imu/data(门控后)
        ──► EKF(轮速 /odom + 门控陀螺) ──► TF odom->base_footprint
        ──► BEVPlace/TEASER 的 map->odom ──► TF map->base_footprint ──► path_follower 读回 yaw

「剧烈转向」的根因假设（已从日志+代码得到强证据）：门控把陀螺 yaw 角速度清零，
但清零仍带着很低的协方差（0.01，比轮速 0.1 更被 EKF 信任），于是 EKF 位姿 yaw 被
「假 0」压住不动；一旦门控放开（|cmd_vel.angular.z| 跨过 0.03），yaw 突然追平真实值，
θe 跳几十度，path_follower 立刻打满 wz=0.45 → 车猛转。

本脚本把每一级都记下来，下次车猛转时看哪一列先跳：
  - 若 cmd_wz 先跳        → 是控制器/路径给的指令本身突变（查 lookahead/θe）
  - 若 imu_wz 0↔非0 抖动  → 门控在转弯时错误清零（查 cmd_vel 是否被别的 publisher 覆盖/断流）
  - 若 odom_yaw 正常走而 ekf_yaw 不动 → EKF yaw 被门控假0压住（实锤本假设）
  - 若 map_yaw 先跳        → map->odom（BEVPlace/TEASER）定位跳变

用法：导航跑起来时另开一个终端
  source install/setup.bash
  python3 diagnostics/steering_monitor.py --out /tmp/steer.csv
CTRL-C 停止；CSV 与屏幕上「!!SPIKE」行一起看。
"""
import argparse
import csv
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener


def qyaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


class SteeringMonitor(Node):
    def __init__(self, out_path):
        super().__init__("steering_monitor")
        self.out_path = out_path
        self.latest = {
            "cmd_wz": None, "cmd_ts": None,
            "odom_yaw": None, "odom_wz": None, "odom_ts": None,
            "imu_wz": None, "imu_ts": None,
        }
        self.prev = {"ekf_yaw": None, "map_yaw": None}
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Imu, "/imu/data", self.on_imu, 10)

        self.f = open(out_path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow([
            "wall_time", "wall_epoch",
            "cmd_wz", "cmd_age_ms",
            "odom_yaw_deg", "odom_wz", "odom_age_ms",
            "imu_wz_gated", "imu_age_ms",
            "ekf_yaw_deg", "map_yaw_deg",
            "gate_active", "ekf_yaw_frozen",
            "note",
        ])
        self.f.flush()
        self.last_line_note = None
        self.create_timer(0.02, self.snapshot)  # 50 Hz
        self.get_logger().info(f"转向链监视器启动 -> {out_path}")

    def on_cmd_vel(self, m):
        self.latest["cmd_wz"] = m.angular.z
        self.latest["cmd_ts"] = time.time()

    def on_odom(self, m):
        self.latest["odom_yaw"] = qyaw(m.pose.pose.orientation) * 180.0 / math.pi
        self.latest["odom_wz"] = m.twist.twist.angular.z
        self.latest["odom_ts"] = time.time()

    def on_imu(self, m):
        self.latest["imu_wz"] = m.angular_velocity.z
        self.latest["imu_ts"] = time.time()

    def _age_ms(self, key):
        t = self.latest.get(key + "_ts")
        return (time.time() - t) * 1000.0 if t else None

    def snapshot(self):
        now = time.time()
        ekf_yaw = self._lookup("odom", "base_footprint")
        map_yaw = self._lookup("map", "base_footprint")

        cmd = self.latest["cmd_wz"]
        odom_wz = self.latest["odom_wz"]
        imu_wz = self.latest["imu_wz"]

        # 门控活动判定：车在真转（轮速 vyaw 明显）但门控后的陀螺≈0
        gate_active = 1 if (odom_wz is not None and imu_wz is not None
                            and abs(odom_wz) > 0.05 and abs(imu_wz) < 0.005) else 0

        # EKF yaw 冻结判定：轮速说在转、EKF yaw 却几乎不动
        ekf_frozen = 0
        if (odom_wz is not None and abs(odom_wz) > 0.05
                and self.prev["ekf_yaw"] is not None and ekf_yaw is not None):
            ekf_frozen = 1 if abs(wrap(ekf_yaw - self.prev["ekf_yaw"])) < 0.3 else 0

        note = []
        if cmd is not None and abs(cmd) > 0.3:
            note.append(f"cmd_wz={cmd:+.2f}")
        if ekf_yaw is not None and self.prev["ekf_yaw"] is not None:
            d = abs(wrap(ekf_yaw - self.prev["ekf_yaw"]))
            if d > 10.0:
                note.append(f"EKF_yaw跳{d:.1f}°")
        if map_yaw is not None and self.prev["map_yaw"] is not None:
            d = abs(wrap(map_yaw - self.prev["map_yaw"]))
            if d > 10.0:
                note.append(f"map_yaw跳{d:.1f}°")
        if gate_active:
            note.append("门控清零中(车在转)")
        if ekf_frozen:
            note.append("EKF_yaw被压住不动")

        if self.prev["ekf_yaw"] is not None:
            self.prev["ekf_yaw"] = ekf_yaw
        elif ekf_yaw is not None:
            self.prev["ekf_yaw"] = ekf_yaw
        if self.prev["map_yaw"] is not None:
            self.prev["map_yaw"] = map_yaw
        elif map_yaw is not None:
            self.prev["map_yaw"] = map_yaw

        note_s = " | ".join(note)
        row = [
            time.strftime("%H:%M:%S"), f"{now:.3f}",
            f"{cmd:.3f}" if cmd is not None else "",
            f"{self._age_ms('cmd'):.0f}" if self.latest.get("cmd_ts") else "",
            f"{self.latest['odom_yaw']:.2f}" if self.latest["odom_yaw"] is not None else "",
            f"{odom_wz:.3f}" if odom_wz is not None else "",
            f"{self._age_ms('odom'):.0f}" if self.latest.get("odom_ts") else "",
            f"{imu_wz:.4f}" if imu_wz is not None else "",
            f"{self._age_ms('imu'):.0f}" if self.latest.get("imu_ts") else "",
            f"{ekf_yaw:.2f}" if ekf_yaw is not None else "",
            f"{map_yaw:.2f}" if map_yaw is not None else "",
            gate_active, ekf_frozen, note_s,
        ]
        self.w.writerow(row)
        self.f.flush()
        if note_s and note_s != self.last_line_note:
            print(f"!!SPIKE {time.strftime('%H:%M:%S')}  {note_s}", flush=True)
            self.last_line_note = note_s

    def _lookup(self, parent, child):
        try:
            t = self.tf.lookup_transform(parent, child, rclpy.time.Time())
            return qyaw(t.transform.rotation) * 180.0 / math.pi
        except Exception:
            return None


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="/tmp/steering_monitor.csv")
    args, _ = p.parse_known_args()
    rclpy.init()
    node = SteeringMonitor(args.out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
