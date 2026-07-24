#!/usr/bin/env python3
"""等待 Nav2 关键生命周期节点全部进入 active，供 launch 延后开放 RViz Goal。"""

import sys
import time

import rclpy
from lifecycle_msgs.srv import GetState
from rclpy.node import Node


class WaitForNav2LifecycleReadyNode(Node):
    def __init__(self):
        super().__init__("wait_for_nav2_lifecycle_ready")
        self.node_names = [
            str(name)
            for name in self.declare_parameter(
                "node_names",
                [
                    "controller_server",
                    "smoother_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                    "waypoint_follower",
                    "velocity_smoother",
                ],
            ).value
        ]
        self.timeout_sec = float(self.declare_parameter("timeout_sec", 60.0).value)
        self.poll_period_sec = float(self.declare_parameter("poll_period_sec", 0.2).value)
        # rclpy Node 已有只读 clients 属性，使用独立字段保存生命周期 service client。
        self.lifecycle_clients = {
            name: self.create_client(GetState, f"/{name}/get_state")
            for name in self.node_names
        }

    def wait(self) -> bool:
        start_monotonic = time.monotonic()
        last_reason = "生命周期服务尚未就绪"
        self.get_logger().info(
            "等待 Nav2 生命周期节点 active 后再开放 RViz Goal："
            + ", ".join(self.node_names)
        )

        while rclpy.ok():
            inactive = []
            for name, client in self.lifecycle_clients.items():
                if not client.service_is_ready():
                    inactive.append(f"{name}=service_unavailable")
                    continue

                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=0.2)
                if not future.done() or future.result() is None:
                    inactive.append(f"{name}=query_timeout")
                    continue

                state = future.result().current_state.label
                if state != "active":
                    inactive.append(f"{name}={state}")

            if not inactive:
                self.get_logger().info("Nav2 生命周期节点均为 active，允许启动 RViz 并发送 Goal。")
                return True

            last_reason = ", ".join(inactive)
            if self.timeout_sec > 0.0 and time.monotonic() - start_monotonic >= self.timeout_sec:
                self.get_logger().error(
                    f"等待 Nav2 生命周期 active 超时：{last_reason}。RViz Goal 未开放。"
                )
                return False

            rclpy.spin_once(self, timeout_sec=self.poll_period_sec)

        return False


def main(args=None):
    rclpy.init(args=args)
    node = WaitForNav2LifecycleReadyNode()
    try:
        ready = node.wait()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ready else 2)


if __name__ == "__main__":
    main()
