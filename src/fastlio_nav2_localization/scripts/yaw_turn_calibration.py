#!/usr/bin/env python3
"""里程计标定：一次跑同时测「转角」和「直线距离」，分离轮距/轮径/IMU 零偏三类误差。

用途：
    对比 EKF 融合输出、轮速 odom、IMU 三者，定位角度/距离误差到底住在哪一层。

    —— 转角（原地转圈）——
      · IMU gyro.z 积分 ≠ 物理转角，轮速 ≈ 物理   → 轴转换绕 z 有 scale/对齐误差（校准 IMU 轴）。
      · 轮速 yaw ≠ 物理转角，IMU ≈ 物理           → 轮距 Wheel_distance 写错（校准轮距）。
      · EKF 与两个源都接近                          → 融合正常。

    —— 直线距离（开直线 1 m）——
      · 轮速 path ≠ 物理距离                        → 轮径 Wheel_Diameter 写错（线性 scale）。
      · 轮速 path ≈ 物理距离，但转角仍偏            → 纯轮距问题（轮径没问题）。
      · 直线偏与转圈偏比例相近（都 ~8%）            → 是轮径错（同时缩放线速度和角速度）。

用法：
    source /opt/ros/humble/setup.bash
    python3 yaw_turn_calibration.py                 # 默认话题
    python3 yaw_turn_calibration.py --ekf /odometry/filtered --odom /odom --imu /imu/data

步骤（两次分别做）：
    A 直线：对准起点，开直线一个已知距离（如 1 m），Ctrl-C 看「直线距离」两行，对比物理距离。
    B 转圈：对准参考物，原地转一个已知角度（建议整圈 360°），Ctrl-C 看「转角」三行，对比物理转角。
"""

import argparse
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def yaw_from_quat(qx, qy, qz, qw):
    # 标准四元数 -> yaw（绕 z，REP-103）：atan2(2(qw*qz+qx*qy), 1-2(qy^2+qz^2))
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class OdomCalibrator(Node):
    def __init__(self, ekf_topic, odom_topic, imu_topic):
        super().__init__("odom_calibrator")
        self.ekf_sub = self.create_subscription(Odometry, ekf_topic, self.on_ekf, 10)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.imu_sub = self.create_subscription(Imu, imu_topic, self.on_imu, 10)

        # ---- EKF：yaw 累计 + 位置路径/位移 ----
        self.ekf_yaw_last = None
        self.ekf_yaw_cum = 0.0
        self.ekf_pos0 = None
        self.ekf_pos_last = None
        self.ekf_path = 0.0

        # ---- 轮速 odom：yaw 累计 + 位置路径/位移 ----
        self.odom_yaw_last = None
        self.odom_yaw_cum = 0.0
        self.odom_pos0 = None
        self.odom_pos_last = None
        self.odom_path = 0.0

        # ---- IMU：gyro.z 积分 ----
        self.gyro_cum = 0.0
        self.last_imu_t = None

        self.got_ekf = False
        self.got_odom = False
        self.got_imu = False

        self.timer = self.create_timer(2.0, self.print_live)

    # ---------- EKF ----------
    def on_ekf(self, msg):
        yaw = yaw_from_quat(
            msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w,
        )
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y

        if self.ekf_yaw_last is None:
            self.ekf_yaw_last = yaw
            self.ekf_pos0 = (x, y)
            self.ekf_pos_last = (x, y)
            return
        self.ekf_yaw_cum += wrap_pi(yaw - self.ekf_yaw_last)
        self.ekf_yaw_last = yaw
        self.ekf_path += math.hypot(x - self.ekf_pos_last[0], y - self.ekf_pos_last[1])
        self.ekf_pos_last = (x, y)
        self.got_ekf = True

    # ---------- 轮速 odom ----------
    def on_odom(self, msg):
        yaw = yaw_from_quat(
            msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w,
        )
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y

        if self.odom_yaw_last is None:
            self.odom_yaw_last = yaw
            self.odom_pos0 = (x, y)
            self.odom_pos_last = (x, y)
            return
        self.odom_yaw_cum += wrap_pi(yaw - self.odom_yaw_last)
        self.odom_yaw_last = yaw
        self.odom_path += math.hypot(x - self.odom_pos_last[0], y - self.odom_pos_last[1])
        self.odom_pos_last = (x, y)
        self.got_odom = True

    # ---------- IMU ----------
    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        gz = msg.angular_velocity.z
        if self.last_imu_t is not None:
            dt = t - self.last_imu_t
            if 0.0 < dt < 0.5:  # 丢弃丢包/重打时间戳的跳变
                self.gyro_cum += gz * dt
        self.last_imu_t = t
        self.got_imu = True

    def displacement(self, pos0, pos_last):
        if pos0 is None or pos_last is None:
            return 0.0
        return math.hypot(pos_last[0] - pos0[0], pos_last[1] - pos0[1])

    def print_live(self):
        ready = self.got_ekf and self.got_odom and self.got_imu
        status = "已收到信号，可开始动作" if ready else "等待信号... "
        self.get_logger().info(
            f"{status} EKF路径={self.ekf_path:.3f}m EKF_yaw={math.degrees(self.ekf_yaw_cum):7.1f}° "
            f"轮速路径={self.odom_path:.3f}m 轮速_yaw={math.degrees(self.odom_yaw_cum):7.1f}° "
            f"IMU={math.degrees(self.gyro_cum):7.1f}°"
        )

    def print_report(self):
        ekf_disp = self.displacement(self.ekf_pos0, self.ekf_pos_last)
        odom_disp = self.displacement(self.odom_pos0, self.odom_pos_last)
        print("\n================ 里程计标定结果 ================")
        print("---- 转角（原地转圈）----")
        print(f"  EKF 融合输出    累计转角 = {math.degrees(self.ekf_yaw_cum):8.2f}°")
        print(f"  轮速 odom       累计转角 = {math.degrees(self.odom_yaw_cum):8.2f}°")
        print(f"  IMU gyro.z 积分 累计转角 = {math.degrees(self.gyro_cum):8.2f}°")
        print("---- 直线距离（开直线）----")
        print(f"  EKF  路径 = {self.ekf_path:.4f} m   位移 = {ekf_disp:.4f} m")
        print(f"  轮速 路径 = {self.odom_path:.4f} m   位移 = {odom_disp:.4f} m")
        print("------------------------------------------------")
        print("对照物理值（如转 360°、开 1 m）判读：")
        print("  转角：IMU≠物理而轮速≈物理 → 轴转换 scale/对齐错；轮速≠物理而IMU≈物理 → 轮距错。")
        print("  距离：轮速路径≠物理 → 轮径 Wheel_Diameter 错；轮速路径≈物理但转角偏 → 纯轮距错。")
        print("  分离：直线偏≈转圈偏(比例相近) → 轮径错(同时缩放线/角)；仅转圈偏 → 轮距错。")
        print("================================================\n")


def main():
    parser = argparse.ArgumentParser(description="里程计标定：转角 + 直线距离 一体的对比工具")
    parser.add_argument("--ekf", default="/odometry/filtered")
    parser.add_argument("--odom", default="/odom")
    parser.add_argument("--imu", default="/imu/data")
    args = parser.parse_args()

    rclpy.init()
    node = OdomCalibrator(args.ekf, args.odom, args.imu)
    node.get_logger().info("标定启动：开直线测距离 / 原地转圈测转角，Ctrl-C 出结果。")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_report()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
