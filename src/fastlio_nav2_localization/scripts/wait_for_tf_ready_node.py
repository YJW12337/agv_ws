#!/usr/bin/env python3
"""等待关键 TF 连续稳定后退出，供 launch 门控 Nav2 生命周期启动。"""

import math
import os
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class WaitForTfReadyNode(Node):
    def __init__(self):
        super().__init__("wait_for_nav2_tf_ready")
        self.global_frame = str(self.declare_parameter("global_frame", "map").value)
        self.parent_frame = str(self.declare_parameter("parent_frame", "odom").value)
        self.child_frame = str(self.declare_parameter("child_frame", "base_link").value)
        self.timeout_sec = float(self.declare_parameter("timeout_sec", 60.0).value)
        self.poll_period_sec = float(self.declare_parameter("poll_period_sec", 0.1).value)
        self.max_age_sec = float(self.declare_parameter("max_age_sec", 0.3).value)
        self.stable_samples = int(self.declare_parameter("stable_samples", 5).value)
        self.required_file = str(self.declare_parameter("required_file", "").value)

        if self.poll_period_sec <= 0.0:
            raise ValueError("poll_period_sec 必须大于 0")
        if self.stable_samples <= 0:
            raise ValueError("stable_samples 必须大于 0")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def wait(self) -> bool:
        if self.required_file and not (
            os.path.isfile(self.required_file) and os.access(self.required_file, os.R_OK)
        ):
            self.get_logger().error(
                f"导航资源不存在或不可读：{self.required_file}。Nav2 navigation 未启动。"
            )
            return False

        if self.required_file:
            self.get_logger().info(f"导航资源检查通过：{self.required_file}")

        start_monotonic = time.monotonic()
        consecutive = 0
        last_reason = "尚未收到 TF"
        required_transforms = [
            (self.parent_frame, self.child_frame),
            (self.global_frame, self.child_frame),
        ]
        self.get_logger().info(
            f"等待 Nav2 必需 TF：{self.parent_frame} -> {self.child_frame}、"
            f"{self.global_frame} -> {self.child_frame}，"
            f"连续有效次数={self.stable_samples}，最大动态 TF age={self.max_age_sec:.3f}s"
        )

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=self.poll_period_sec)
            try:
                now_sec = self.get_clock().now().nanoseconds * 1.0e-9
                ages = []
                all_fresh = True
                for target_frame, source_frame in required_transforms:
                    transform = self.tf_buffer.lookup_transform(
                        target_frame,
                        source_frame,
                        Time(),
                        timeout=Duration(seconds=0.0),
                    )
                    stamp_sec = (
                        float(transform.header.stamp.sec)
                        + float(transform.header.stamp.nanosec) * 1.0e-9
                    )
                    # 静态 TF 的时间戳允许为 0；动态 TF 必须足够新，避免刚连上陈旧缓存就启动。
                    age_sec = 0.0 if stamp_sec <= 0.0 else now_sec - stamp_sec
                    ages.append(f"{target_frame}->{source_frame} age={age_sec:.3f}s")
                    if stamp_sec > 0.0 and not (
                        math.isfinite(age_sec) and -0.1 <= age_sec <= self.max_age_sec
                    ):
                        all_fresh = False

                if all_fresh:
                    consecutive += 1
                    last_reason = "，".join(ages)
                    if consecutive >= self.stable_samples:
                        self.get_logger().info(
                            "Nav2 局部与全局 TF 链均已稳定："
                            f"{last_reason}；允许启动导航栈。"
                        )
                        return True
                else:
                    consecutive = 0
                    last_reason = f"TF 过旧或时间超前：{'，'.join(ages)}"
            except TransformException as error:
                consecutive = 0
                last_reason = str(error)

            if self.timeout_sec > 0.0 and time.monotonic() - start_monotonic >= self.timeout_sec:
                self.get_logger().error(
                    f"等待 TF 超时：{self.parent_frame} -> {self.child_frame}、"
                    f"{self.global_frame} -> {self.child_frame}；"
                    f"最后原因：{last_reason}。Nav2 navigation 未启动。"
                )
                return False

        return False


def main(args=None):
    rclpy.init(args=args)
    node = WaitForTfReadyNode()
    try:
        ready = node.wait()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ready else 2)


if __name__ == "__main__":
    main()
