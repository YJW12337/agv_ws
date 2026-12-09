#!/usr/bin/env python3
# ============================================================================
# publish_route_for_rviz.py — 把完整路线 + 停靠点发布到 RViz (只显示, 不控制车)
#
# 用法:
#   source /home/yu/cleaner/install/setup.bash
#   python3 src/fastlio_nav2_localization/scripts/publish_route_for_rviz.py \
#     --route mapping_sessions/2026-11-04_09-56-46_leveled/joined.yaml \
#     --docks mapping_sessions/2026-11-04_09-56-46_leveled/joined_dock_points.yaml
#
# 话题:
#   /route_for_rviz        nav_msgs/Path          绿色路线
#   /dock_points_for_rviz  visualization_msgs/MarkerArray  红色球(#序号)+黄色朝向箭头
#
# RViz:
#   rviz2 -d src/fastlio_nav2_localization/rviz/route_overview.rviz
# ============================================================================

import argparse
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def load_params(path: str):
    """读 path_recorder / waypoint_docking 风格的 YAML, 返回 ros__parameters."""
    import yaml
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: 不是 YAML 字典")
    for _key, value in data.items():
        if isinstance(value, dict) and "ros__parameters" in value:
            return value["ros__parameters"]
    raise ValueError(f"{path}: 找不到 ros__parameters")


def load_route(path: str):
    prm = load_params(path)
    raw = prm.get("recorded_path", [])
    if len(raw) < 2:
        raise ValueError(f"{path}: 路径点不足 ({len(raw)})")
    frame = prm.get("global_frame", "map")
    poses = [(float(v[0]), float(v[1]), float(v[2]) if len(v) > 2 else 0.0) for v in raw]
    return frame, poses


def load_docks(path: str, default_frame: str):
    prm = load_params(path)
    raw = prm.get("dock_points", [])
    frame = prm.get("global_frame", default_frame)
    docks = [(float(v[0]), float(v[1]), float(v[2]) if len(v) > 2 else 0.0,
              float(v[3]) if len(v) > 3 else 0.0) for v in raw]
    return frame, docks


class RouteForRviz(Node):
    def __init__(self, route_path: str, docks_path: str):
        super().__init__("route_for_rviz")
        self.frame, self.route = load_route(route_path)
        self.dock_frame, self.docks = load_docks(docks_path, self.frame)

        qos = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.path_pub = self.create_publisher(Path, "/route_for_rviz", qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/dock_points_for_rviz", qos)

        self.path_msg = self.build_path()
        self.marker_msg = None
        self.create_timer(1.0, self.publish_all)
        self.get_logger().info(
            f"路线 {len(self.route)} 点, 停靠点 {len(self.docks)} 个 "
            f"(frame={self.frame}), 发布 /route_for_rviz + /dock_points_for_rviz")
        for i, (x, y, yaw, _stay) in enumerate(self.docks, 1):
            self.get_logger().info(
                f"  #{i}: ({x:.3f}, {y:.3f}) yaw={math.degrees(yaw):.1f}°")

    def build_path(self) -> Path:
        msg = Path()
        msg.header.frame_id = self.frame
        for x, y, yaw in self.route:
            ps = PoseStamped()
            ps.header.frame_id = self.frame
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = 0.0
            ps.pose.orientation.z, ps.pose.orientation.w = yaw_to_quat(yaw)[2:]
            msg.poses.append(ps)
        return msg

    def build_markers(self) -> MarkerArray:
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()

        clear = Marker()
        clear.header.stamp = now
        clear.header.frame_id = self.dock_frame
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for i, (x, y, yaw, _stay) in enumerate(self.docks, 1):
            sphere = Marker()
            sphere.header.stamp = now
            sphere.header.frame_id = self.dock_frame
            sphere.ns = "docks"
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = x
            sphere.pose.position.y = y
            sphere.pose.position.z = 0.25
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.45
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 1.0, 0.15, 0.1, 0.9
            arr.markers.append(sphere)

            label = Marker()
            label.header.stamp = now
            label.header.frame_id = self.dock_frame
            label.ns = "dock_labels"
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = x
            label.pose.position.y = y
            label.pose.position.z = 1.3
            label.pose.orientation.w = 1.0
            label.scale.z = 0.8
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f"#{i}"
            arr.markers.append(label)

            arrow = Marker()
            arrow.header.stamp = now
            arrow.header.frame_id = self.dock_frame
            arrow.ns = "dock_yaw"
            arrow.id = i
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = x
            arrow.pose.position.y = y
            arrow.pose.position.z = 0.35
            arrow.pose.orientation.z, arrow.pose.orientation.w = yaw_to_quat(yaw)[2:]
            arrow.scale.x = 1.5   # 箭头长度
            arrow.scale.y = 0.16
            arrow.scale.z = 0.20
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.9, 0.1, 0.95
            arr.markers.append(arrow)

        return arr

    def publish_all(self):
        now = self.get_clock().now().to_msg()
        self.path_msg.header.stamp = now
        self.path_pub.publish(self.path_msg)
        if self.marker_msg is None:
            self.marker_msg = self.build_markers()
        # 时间戳保持刷新, RViz 不会因为消息太旧而隐藏
        for m in self.marker_msg.markers:
            m.header.stamp = now
        self.marker_pub.publish(self.marker_msg)


def main():
    parser = argparse.ArgumentParser(description="发布完整路线和停靠点到 RViz")
    parser.add_argument("--route", required=True, help="path_recorder 格式的路线 YAML")
    parser.add_argument("--docks", required=True, help="waypoint_docking 格式的停靠点 YAML")
    args, _unknown = parser.parse_known_args()

    rclpy.init()
    node = RouteForRviz(os.path.abspath(args.route), os.path.abspath(args.docks))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
