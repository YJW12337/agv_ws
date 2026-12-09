#!/usr/bin/env python3
"""按「动作段」对比 轮速 yaw 和 陀螺 yaw —— 判 odom 说车偏了/没偏到底谁在说谎。

为什么需要它：
    /odom 的 yaw 完全由左右轮反馈算出来（wz=(vL-vR)/0.48），没有第二个传感器交叉验证。
    所以「轮速说右偏 1.4°、人眼看车几乎没动」有两种完全不同的原因：
      a) 真转向（机械/载荷让车确实转了）—— 只是人眼看不出 1°
      b) 伪差速（某一个轮子打滑/反馈抖，轮子转得比实际滚得快）
    两者在 /odom 上长得一模一样，只有陀螺能分开：a 陀螺会看到同样的 1.4°，b 陀螺 ≈ 0。

分段规则：
    /cmd_vel 有动静(|vx|>0.02 或 |wz|>0.02) 就开一段，连续静止 0.5s 就收一段。
    每段分别积 轮速 wz 和 陀螺 wz，报「全程」和「前 1.2s(起步瞬态)」两个窗口。

前置（重要）：
    imu_republish.yaml 的 enable_motion_gate 必须设 false 并重启节点，
    否则直行时(|cmd_wz|<0.03) 陀螺 z 被清零，本脚本测到的全是 0。

用法：
    source /opt/ros/humble/setup.bash && source ~/cleaner/install/setup.bash
    python3 odom_gyro_segment.py                       # 前台跑，每段结束打一行，Ctrl-C 出总表
    python3 odom_gyro_segment.py --csv /tmp/seg.csv    # 原始采样同时落盘备查

动作脚本（照做，一轮 5 分钟）：
    1) 静止 10s                          -> 看零偏
    2) 原地左转 ~90°、右转 ~90°           -> 看转角段
    3) 直线起步走 3m，停 3s，重复 5 次     -> 看起步瞬态（核心）
    4) 直线走 30~50m 不停                 -> 看长直行
"""

import argparse
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist

IDLE_SPLIT_SEC = 0.5   # 静止多久算一段结束
TAIL_SEC = 0.2         # 收段时多留一点尾巴（底盘惯性）
LAUNCH_SEC = 1.2       # 「起步瞬态」窗口长度
HIST_SEC = 120.0       # 保留多久的采样用于积分


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class OdomGyroSegment(Node):
    def __init__(self, odom_topic, imu_topic, cmd_topic, csv_path):
        super().__init__("odom_gyro_segment")
        self.odom_s = deque(maxlen=12000)   # (t, wz_rad_s, vx)
        self.imu_s = deque(maxlen=24000)    # (t, wz_rad_s)
        self.cmd_s = deque(maxlen=4000)     # (t, vx, wz)
        self.segments = []
        self.cur = None
        self.csv = open(csv_path, "w") if csv_path else None
        if self.csv:
            self.csv.write("t_wall,topic,vx,wz\n")

        self.create_subscription(Odometry, odom_topic, self.on_odom, 50)
        self.create_subscription(Imu, imu_topic, self.on_imu, 100)
        self.create_subscription(Twist, cmd_topic, self.on_cmd, 50)
        self.get_logger().info(
            f"分段对比启动: odom={odom_topic} imu={imu_topic} cmd={cmd_topic}"
        )

    # ---------- 采样 ----------
    def on_odom(self, msg):
        t = stamp_sec(msg.header.stamp) or time.time()
        wz = msg.twist.twist.angular.z
        vx = msg.twist.twist.linear.x
        self.odom_s.append((t, wz, vx))
        if self.csv:
            self.csv.write(f"{t:.4f},odom,{vx:.4f},{wz:.6f}\n")

    def on_imu(self, msg):
        t = stamp_sec(msg.header.stamp) or time.time()
        wz = msg.angular_velocity.z
        self.imu_s.append((t, wz))
        if self.csv:
            self.csv.write(f"{t:.4f},imu,0,{wz:.6f}\n")

    def on_cmd(self, msg):
        vx, wz = msg.linear.x, msg.angular.z
        moving = abs(vx) > 0.02 or abs(wz) > 0.02
        t = time.time()
        if self.csv:
            self.csv.write(f"{t:.4f},cmd,{vx:.4f},{wz:.6f}\n")

        if moving:
            if self.cur is None:
                self.cur = {"t0": t, "t_last": t, "vx": 0.0, "wz": 0.0}
            self.cur["t_last"] = t
            self.cur["vx"] = max(self.cur["vx"], abs(vx))
            self.cur["wz"] = max(self.cur["wz"], abs(wz))
        elif self.cur is not None and t - self.cur["t_last"] > IDLE_SPLIT_SEC:
            self.close_segment(self.cur["t_last"] + TAIL_SEC)

    def close_segment(self, t1):
        seg = self.cur
        self.cur = None
        t0 = seg["t0"]
        if t1 - t0 < 0.3:      # 太短，丢弃
            return
        seg["t1"] = t1
        seg["wheel_all"] = self.integrate_odom(t0, t1)
        seg["gyro_all"] = self.integrate_imu(t0, t1)
        seg["wheel_launch"] = self.integrate_odom(t0, min(t0 + LAUNCH_SEC, t1))
        seg["gyro_launch"] = self.integrate_imu(t0, min(t0 + LAUNCH_SEC, t1))
        seg["dist"] = self.distance(t0, t1)
        self.segments.append(seg)
        print(
            f"#{len(self.segments):<2d} 收段 {seg['t1'] - seg['t0']:5.2f}s {seg['dist']:5.2f}m "
            f"轮速{math.degrees(seg['wheel_all']):+6.2f}° 陀螺{math.degrees(seg['gyro_all']):+6.2f}°",
            flush=True,
        )

    # ---------- 积分 ----------
    @staticmethod
    def _integrate(samples, t0, t1, idx):
        acc = 0.0
        prev = None
        for s in samples:
            if prev is not None:
                if t0 <= prev[0] and s[0] <= t1:
                    acc += 0.5 * (prev[idx] + s[idx]) * (s[0] - prev[0])
            prev = s
        return acc

    def integrate_odom(self, t0, t1):
        return self._integrate(self.odom_s, t0, t1, 1)

    def integrate_imu(self, t0, t1):
        return self._integrate(self.imu_s, t0, t1, 1)

    def distance(self, t0, t1):
        acc = 0.0
        prev = None
        for t, wz, vx in self.odom_s:
            if prev is not None and t0 <= prev[0] and t <= t1:
                acc += abs(0.5 * (prev[2] + vx)) * (t - prev[0])
            prev = (t, wz, vx)
        return acc

    # ---------- 输出 ----------
    def verdict(self, seg):
        w_all = math.degrees(seg["wheel_all"])
        g_all = math.degrees(seg["gyro_all"])
        w_lau = math.degrees(seg["wheel_launch"])
        g_lau = math.degrees(seg["gyro_launch"])
        d_all = w_all - g_all
        d_lau = w_lau - g_lau

        if abs(w_all) < 0.30 and abs(g_all) < 0.30:
            base = "直行无转向"
        elif abs(g_all) >= 0.30 and abs(w_all) >= 0.30 and 0.85 <= (w_all / g_all if g_all else 0) <= 1.15:
            base = "两者一致=真转向(轮距/轮径标定)"
        elif abs(g_all) < 0.30 and abs(w_all) >= 0.50:
            base = "轮速说转了、陀螺说没转 -> 打滑/伪差速"
        elif abs(w_all) < 0.30 and abs(g_all) >= 0.50:
            base = "陀螺说转了、轮速没看出来 -> 轮速漏检(标定/单轮跳变)"
        else:
            base = "两者都有但差得多 -> 混合(先查标定再查打滑)"

        extra = ""
        if abs(d_lau) >= 0.30 and abs(d_all) < abs(d_lau) * 0.7:
            extra = f"；瞬态偏{abs(d_lau):.2f}°后回正 -> 起步瞬态伪差速"
        elif abs(d_lau) >= 0.30:
            extra = f"；起步就偏{abs(d_lau):.2f}°且保持"
        return base + extra

    def print_segment(self, n, seg):
        w_all = math.degrees(seg["wheel_all"])
        g_all = math.degrees(seg["gyro_all"])
        w_lau = math.degrees(seg["wheel_launch"])
        g_lau = math.degrees(seg["gyro_launch"])
        kind = "原地转" if seg["vx"] < 0.05 else ("直行" if seg["wz"] < 0.02 else "边走边转")
        line = (
            f"#{n:<2d} {kind} {seg['t1'] - seg['t0']:5.2f}s {seg['dist']:5.2f}m "
            f"| 全程 轮速{w_all:+6.2f}° 陀螺{g_all:+6.2f}° 差{w_all - g_all:+6.2f}° "
            f"| 前1.2s 轮速{w_lau:+6.2f}° 陀螺{g_lau:+6.2f}° 差{w_lau - g_lau:+6.2f}° "
            f"| {self.verdict(seg)}"
        )
        print(line, flush=True)

    def print_report(self):
        if self.cur is not None:
            self.close_segment(self.cur["t_last"] + TAIL_SEC)
        if not self.segments:
            print("\n[!] 没抓到任何动作段：确认 /cmd_vel 有在发、车真的动过。\n")
            return

        gyro_dead = all(abs(s["gyro_all"]) < 1e-9 and abs(s["gyro_launch"]) < 1e-9
                        for s in self.segments)
        print("\n================ 轮速 vs 陀螺 分段对比 ================")
        for i, s in enumerate(self.segments, 1):
            self.print_segment(i, s)

        moving = [s for s in self.segments if s["dist"] > 0.5]
        if moving:
            sw = sum(s["wheel_all"] for s in moving)
            sg = sum(s["gyro_all"] for s in moving)
            print("------------------------------------------------------")
            print(f"  合计(直行段): 轮速 {math.degrees(sw):+.2f}°  陀螺 {math.degrees(sg):+.2f}°  "
                  f"差 {math.degrees(sw - sg):+.2f}°")
            for s in moving:
                w = math.degrees(s["wheel_all"])
                if abs(w) > 0.2 and s["dist"] > 1.0:
                    lat = s["dist"] * math.sin(abs(w) * math.pi / 180.0)
                    print(f"    {s['dist']:5.1f}m 段 轮速偏 {w:+.2f}° -> 横向 {lat * 100:5.1f}cm")
        if gyro_dead:
            print("\n  [!] 陀螺全程恒为 0 —— enable_motion_gate 没关，测不出来！")
            print("      改 config/imu_republish.yaml: enable_motion_gate: false 后重启 imu_republish 节点。")
        print("------------------------------------------------------")
        print("  判读：")
        print("   轮速≈陀螺 ±0.3°      -> odom 是诚实的，偏是『轮距/轮径标定』或真转向")
        print("   轮速>陀螺 且只在起步  -> 打滑/伪差速，编码器治不了，必须用陀螺")
        print("   轮速>陀螺 且全程保持  -> 某一轮打滑或反馈偏大（查底盘 CSV 的单轮 erpm）")
        print("   陀螺>轮速            -> 轮速漏检：轮径偏小 / 反馈采样跳变被丢")
        print("======================================================\n")


def main():
    parser = argparse.ArgumentParser(description="按动作段对比 轮速 yaw 与 陀螺 yaw")
    parser.add_argument("--odom", default="/odom")
    parser.add_argument("--imu", default="/imu/data")
    parser.add_argument("--cmd", default="/cmd_vel")
    parser.add_argument("--csv", default="")
    args = parser.parse_args()

    rclpy.init()
    node = OdomGyroSegment(args.odom, args.imu, args.cmd, args.csv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_report()
        if node.csv:
            node.csv.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
