#!/usr/bin/env python3
"""静置采样 yaw 陀螺零偏，供 imu_republish_node 的 gyro_bias_z 补偿使用。

原理：
    机器人完全静止时，/imu/data 的 angular_velocity.z 应恒为 0；实际读到的非零均值
    就是 yaw 陀螺零偏（rad/s）。把它填进 imu_republish.yaml 的 gyro_bias_z，
    imu_republish_node 会在重映射后减去它，消除零偏导致的 yaw 漂移（左转/右转不对称的根源）。

前置：
    1. 机器人静止（别碰、别震，放在平整地面）。
    2. 临时把 imu_republish.yaml 的 enable_motion_gate 设 false——否则静止时 yaw 角速度
       被运动门控清零，采到的全是 0，测不出零偏。重启 imu_republish_node 后再跑本脚本。

用法：
    python3 gyro_bias_sampler.py                  # 采样 30s
    python3 gyro_bias_sampler.py --duration 60    # 采样 60s（更稳）
    python3 gyro_bias_sampler.py --imu /imu/data  # 指定话题
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class GyroBiasSampler(Node):
    def __init__(self, topic):
        super().__init__("gyro_bias_sampler")
        self.samples = []
        self.sub = self.create_subscription(Imu, topic, self.on_imu, 50)

    def on_imu(self, msg):
        self.samples.append(msg.angular_velocity.z)

    def report(self):
        n = len(self.samples)
        if n == 0:
            print("没有采到样本，检查话题是否在发、imu_republish_node 是否在跑。")
            return
        mean = sum(self.samples) / n
        var = sum((x - mean) ** 2 for x in self.samples) / n
        std = math.sqrt(var)
        print("\n================ 陀螺零偏采样结果 ================")
        print(f"样本数: {n}")
        print(f"angular_velocity.z 均值 = {mean:+.6f} rad/s  ({math.degrees(mean):+.5f} °/s)")
        print(f"angular_velocity.z 标准差 = {std:.6f} rad/s")
        print("--------------------------------------------------")
        print("把下面这行填进 imu_republish.yaml:")
        print(f"    gyro_bias_z: {mean:+.6f}")
        print("==================================================\n")


def main():
    parser = argparse.ArgumentParser(description="静置采样 yaw 陀螺零偏")
    parser.add_argument("--imu", default="/imu/data")
    parser.add_argument("--duration", type=float, default=30.0, help="总采样时长（秒）")
    parser.add_argument("--warmup", type=float, default=2.0, help="预热时长（秒），丢弃启动瞬态样本")
    args = parser.parse_args()

    rclpy.init()
    node = GyroBiasSampler(args.imu)
    node.get_logger().info(f"采样 {args.imu} 的 angular_velocity.z，总时长 {args.duration}s，预热 {args.warmup}s")
    start = time.monotonic()
    warmup_done = False
    try:
        while rclpy.ok() and time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not warmup_done and time.monotonic() - start >= args.warmup:
                node.samples.clear()  # 丢弃预热期样本
                warmup_done = True
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
