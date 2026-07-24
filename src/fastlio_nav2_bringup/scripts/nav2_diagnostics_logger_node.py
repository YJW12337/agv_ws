#!/usr/bin/env python3
"""持久化记录 Nav2 action、速度、TF 时效性和关键运行错误。"""

import csv
import json
import math
import os
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Optional, Set, Tuple

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, Path as NavPath
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_action_status_default,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def finite_or_empty(value: float):
    return "" if not math.isfinite(value) else f"{value:.9f}"


def finite_or_none(value: float):
    return None if not math.isfinite(value) else value


def quaternion_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class HeaderTracker:
    """保存带 Header 消息的最新时间戳和到达间隔。"""

    def __init__(self):
        self.stamp_sec = math.nan
        self.receive_ros_sec = math.nan
        self.receive_gap_sec = math.nan
        self.count = 0

    def update(self, stamp, receive_ros_sec: float):
        if math.isfinite(self.receive_ros_sec):
            self.receive_gap_sec = receive_ros_sec - self.receive_ros_sec
        self.stamp_sec = stamp_to_sec(stamp)
        self.receive_ros_sec = receive_ros_sec
        self.count += 1

    def age(self, now_sec: float) -> float:
        if not math.isfinite(self.stamp_sec):
            return math.nan
        return now_sec - self.stamp_sec


class TwistTracker:
    """保存无 Header 速度消息的最新接收时间和值。"""

    def __init__(self):
        self.receive_ros_sec = math.nan
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        self.count = 0

    def update(self, msg: Twist, receive_ros_sec: float):
        self.receive_ros_sec = receive_ros_sec
        self.linear_x = msg.linear.x
        self.linear_y = msg.linear.y
        self.angular_z = msg.angular.z
        self.count += 1

    def age(self, now_sec: float) -> float:
        if not math.isfinite(self.receive_ros_sec):
            return math.nan
        return now_sec - self.receive_ros_sec


class PathTracker(HeaderTracker):
    """保存全局/局部路径的时效、端点和长度，避免只记录路径点数量。"""

    def __init__(self):
        super().__init__()
        self.pose_count = 0
        self.length_m = math.nan
        self.start_x = math.nan
        self.start_y = math.nan
        self.end_x = math.nan
        self.end_y = math.nan
        self.end_yaw_rad = math.nan

    def update_path(self, msg: NavPath, receive_ros_sec: float):
        self.update(msg.header.stamp, receive_ros_sec)
        self.pose_count = len(msg.poses)
        self.length_m = 0.0
        if not msg.poses:
            self.start_x = self.start_y = self.end_x = self.end_y = self.end_yaw_rad = math.nan
            return
        first = msg.poses[0].pose
        last = msg.poses[-1].pose
        self.start_x = first.position.x
        self.start_y = first.position.y
        self.end_x = last.position.x
        self.end_y = last.position.y
        self.end_yaw_rad = quaternion_yaw(last.orientation)
        for previous, current in zip(msg.poses, msg.poses[1:]):
            dx = current.pose.position.x - previous.pose.position.x
            dy = current.pose.position.y - previous.pose.position.y
            self.length_m += math.hypot(dx, dy)

    def endpoint_key(self):
        if not math.isfinite(self.end_x) or not math.isfinite(self.end_y):
            return None
        # 路径中间点重采样不应制造事件；只在有效终点明显变化时记录。
        return (
            round(self.end_x, 2),
            round(self.end_y, 2),
            round(self.end_yaw_rad, 2),
        )


class NavigationFeedbackTracker:
    """保存 NavigateToPose feedback，直接记录剩余距离与恢复次数。"""

    def __init__(self):
        self.receive_ros_sec = math.nan
        self.navigation_time_sec = math.nan
        self.distance_remaining_m = math.nan
        self.recovery_count = 0
        self.current_x = math.nan
        self.current_y = math.nan
        self.current_yaw_rad = math.nan

    def update(self, msg, receive_ros_sec: float):
        feedback = msg.feedback
        self.receive_ros_sec = receive_ros_sec
        self.navigation_time_sec = stamp_to_sec(feedback.navigation_time)
        self.distance_remaining_m = float(feedback.distance_remaining)
        self.recovery_count = int(feedback.number_of_recoveries)
        self.current_x = feedback.current_pose.pose.position.x
        self.current_y = feedback.current_pose.pose.position.y
        self.current_yaw_rad = quaternion_yaw(feedback.current_pose.pose.orientation)

    def age(self, now_sec: float) -> float:
        if not math.isfinite(self.receive_ros_sec):
            return math.nan
        return now_sec - self.receive_ros_sec


class Nav2DiagnosticsLogger(Node):
    def __init__(self):
        super().__init__("nav2_diagnostics_logger_node")

        # 元数据记录解析后的绝对目录，避免日志被移动/旧 launch 改写后无法追溯实际位置。
        self.output_dir = Path(
            self.declare_parameter("output_dir", "nav2_diagnostics").value
        ).expanduser().resolve()
        self.sample_period_sec = float(self.declare_parameter("sample_period_sec", 0.1).value)
        self.flush_period_sec = float(self.declare_parameter("flush_period_sec", 1.0).value)
        self.tf_stale_threshold_sec = float(
            self.declare_parameter("tf_stale_threshold_sec", 0.3).value
        )
        self.sensor_stale_threshold_sec = float(
            self.declare_parameter("sensor_stale_threshold_sec", 0.5).value
        )
        self.cmd_timeout_sec = float(self.declare_parameter("cmd_timeout_sec", 1.0).value)
        self.nonzero_cmd_threshold = float(
            self.declare_parameter("nonzero_cmd_threshold", 1.0e-4).value
        )
        self.lifecycle_poll_period_sec = float(
            self.declare_parameter("lifecycle_poll_period_sec", 2.0).value
        )
        # Humble 中 Log.WARN 类常量在部分 Python 生成代码里表现为 bytes，参数默认值直接用整数。
        self.rosout_min_level = int(self.declare_parameter("rosout_min_level", 30).value)
        self.rosout_dedupe_sec = float(
            self.declare_parameter("rosout_dedupe_sec", 1.0).value
        )
        self.rosout_repeat_report_sec = float(
            self.declare_parameter("rosout_repeat_report_sec", 15.0).value
        )
        self.health_transition_hold_sec = float(
            self.declare_parameter("health_transition_hold_sec", 0.5).value
        )
        self.publisher_poll_period_sec = float(
            self.declare_parameter("publisher_poll_period_sec", 5.0).value
        )
        self.plan_stale_threshold_sec = float(
            self.declare_parameter("plan_stale_threshold_sec", 2.0).value
        )
        self.localization_detail_period_sec = float(
            self.declare_parameter("localization_detail_period_sec", 5.0).value
        )
        self.action_summary_period_sec = float(
            self.declare_parameter("action_summary_period_sec", 10.0).value
        )

        self.map_frame = str(self.declare_parameter("map_frame", "map").value)
        self.odom_frame = str(self.declare_parameter("odom_frame", "odom").value)
        self.base_frame = str(self.declare_parameter("base_frame", "base_link").value)
        self.base_footprint_frame = str(
            self.declare_parameter("base_footprint_frame", "base_footprint").value
        )
        self.cloud_topic = str(
            self.declare_parameter("cloud_topic", "/cloud_registered_imu").value
        )
        self.odom_topic = str(
            self.declare_parameter("odom_topic", "/fastlio_nav2/odom").value
        )
        self.cmd_vel_nav_topic = str(
            self.declare_parameter("cmd_vel_nav_topic", "/cmd_vel_nav").value
        )
        self.cmd_vel_topic = str(self.declare_parameter("cmd_vel_topic", "/cmd_vel").value)
        self.goal_topic = str(self.declare_parameter("goal_topic", "/goal_pose").value)
        self.plan_topic = str(self.declare_parameter("plan_topic", "/plan").value)
        self.local_plan_topic = str(
            self.declare_parameter("local_plan_topic", "/local_plan").value
        )
        self.localization_status_topic = str(
            self.declare_parameter(
                "localization_status_topic", "/fastlio_nav2/bevplace/local_tracking/status"
            ).value
        )
        self.bevplace_status_topic = str(
            self.declare_parameter(
                "bevplace_status_topic", "/fastlio_nav2/bevplace/status"
            ).value
        )
        self.bevplace_verifier_status_topic = str(
            self.declare_parameter(
                "bevplace_verifier_status_topic", "/fastlio_nav2/bevplace/verifier/status"
            ).value
        )
        self.bevplace_seed_topic = str(
            self.declare_parameter(
                "bevplace_seed_topic", "/fastlio_nav2/bevplace/local_tracking_seed"
            ).value
        )
        self.lifecycle_nodes = list(
            self.declare_parameter(
                "lifecycle_nodes",
                [
                    "map_server",
                    "controller_server",
                    "planner_server",
                    "bt_navigator",
                    "behavior_server",
                    "velocity_smoother",
                ],
            ).value
        )
        self.rosout_logger_filters = list(
            self.declare_parameter(
                "rosout_logger_filters",
                [
                    "controller_server",
                    "planner_server",
                    "bt_navigator",
                    "behavior_server",
                    "local_costmap",
                    "global_costmap",
                    "velocity_smoother",
                    "teaser_feature_relocalization_node",
                    "bevplace_relocalization_node",
                ],
            ).value
        )

        if self.sample_period_sec <= 0.0 or self.flush_period_sec <= 0.0:
            raise ValueError("sample_period_sec 和 flush_period_sec 必须大于 0")

        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.timeseries_path = self.output_dir / "nav2_timeseries.csv"
        self.events_path = self.output_dir / "nav2_events.csv"
        self.summary_path = self.output_dir / "nav2_diagnostics_metadata.json"

        self.timeseries_file = self.timeseries_path.open(
            "w", encoding="utf-8", newline="", buffering=1
        )
        self.events_file = self.events_path.open("w", encoding="utf-8", newline="", buffering=1)
        self.timeseries_writer = csv.writer(self.timeseries_file)
        self.events_writer = csv.writer(self.events_file)
        self._write_headers()
        self._write_metadata()

        self.sample_index = 0
        self.cloud = HeaderTracker()
        self.odom = HeaderTracker()
        self.cmd_vel_nav = TwistTracker()
        self.cmd_vel = TwistTracker()
        self.global_plan = PathTracker()
        self.local_plan = PathTracker()
        self.navigation_feedback = NavigationFeedbackTracker()
        self.action_states: Dict[str, Tuple[str, int, float]] = {}
        self.action_goal_states: Dict[Tuple[str, str], int] = {}
        self.action_counters: Dict[str, Dict[str, int]] = {}
        self.action_counter_reported: Dict[str, Dict[str, int]] = {}
        self.last_action_summary_sec = -math.inf
        self.lifecycle_states: Dict[str, str] = {}
        self.lifecycle_futures: Dict[str, object] = {}
        self.localization_status = ""
        self.localization_brief = ""
        self.last_localization_detail_sec = -math.inf
        self.component_statuses: Dict[str, str] = {}
        self.health_states: Dict[str, str] = {}
        self.health_pending: Dict[str, Tuple[str, float, object]] = {}
        self.health_state_since: Dict[str, float] = {}
        self.rosout_last_seen: Dict[Tuple[str, str], float] = {}
        self.rosout_repeats: Dict[Tuple[str, str], Dict[str, object]] = {}
        self.latest_rosout_by_logger: Dict[str, Tuple[float, int, str]] = {}
        self.global_plan_endpoint_key = None
        self.local_plan_endpoint_key = None
        self.last_feedback_recovery_count = 0
        self.publisher_snapshots: Dict[str, Tuple[str, ...]] = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        default_qos = QoSProfile(depth=50)
        self.create_subscription(PointCloud2, self.cloud_topic, self._cloud_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self._odom_callback, qos_profile_sensor_data)
        self.create_subscription(Twist, self.cmd_vel_nav_topic, self._cmd_vel_nav_callback, default_qos)
        self.create_subscription(Twist, self.cmd_vel_topic, self._cmd_vel_callback, default_qos)
        self.create_subscription(PoseStamped, self.goal_topic, self._goal_callback, default_qos)
        self.create_subscription(NavPath, self.plan_topic, self._plan_callback, default_qos)
        self.create_subscription(NavPath, self.local_plan_topic, self._local_plan_callback, default_qos)
        self.create_subscription(
            NavigateToPose.Impl.FeedbackMessage,
            "/navigate_to_pose/_action/feedback",
            self._navigate_feedback_callback,
            default_qos,
        )
        self.create_subscription(String, self.localization_status_topic, self._localization_callback, default_qos)
        self.create_subscription(
            String,
            self.bevplace_status_topic,
            lambda msg: self._component_status_callback("relocalization", msg),
            default_qos,
        )
        self.create_subscription(
            String,
            self.bevplace_verifier_status_topic,
            lambda msg: self._component_status_callback("verifier", msg),
            default_qos,
        )
        seed_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.bevplace_seed_topic,
            self._bevplace_seed_callback,
            seed_qos,
        )
        self.create_subscription(Log, "/rosout", self._rosout_callback, QoSProfile(depth=200))

        self.action_topics = {
            "navigate_to_pose": "/navigate_to_pose/_action/status",
            "compute_path_to_pose": "/compute_path_to_pose/_action/status",
            "follow_path": "/follow_path/_action/status",
            "spin": "/spin/_action/status",
            "backup": "/backup/_action/status",
        }
        self.action_subscriptions = []
        for name, topic in self.action_topics.items():
            self.action_subscriptions.append(
                self.create_subscription(
                    GoalStatusArray,
                    topic,
                    lambda msg, action_name=name: self._action_status_callback(action_name, msg),
                    qos_profile_action_status_default,
                )
            )

        self.lifecycle_clients = {
            name: self.create_client(GetState, f"/{name}/get_state")
            for name in self.lifecycle_nodes
        }

        self.sample_timer = self.create_timer(self.sample_period_sec, self._sample)
        self.flush_timer = self.create_timer(self.flush_period_sec, self._flush)
        self.lifecycle_timer = self.create_timer(
            self.lifecycle_poll_period_sec, self._poll_lifecycle_states
        )
        self.publisher_timer = self.create_timer(
            self.publisher_poll_period_sec, self._poll_publishers
        )

        self._event(
            "LOGGER",
            "logger_started",
            "ACTIVE",
            {"output_dir": str(self.output_dir), "pid": os.getpid()},
        )
        self.get_logger().info(f"Nav2 诊断日志目录: {self.output_dir}")

    def _write_headers(self):
        self.timeseries_writer.writerow(
            [
                "sample_index",
                "wall_time_iso",
                "ros_time_sec",
                "cloud_stamp_sec",
                "cloud_age_sec",
                "cloud_rx_gap_sec",
                "odom_stamp_sec",
                "odom_age_sec",
                "odom_rx_gap_sec",
                "map_odom_stamp_sec",
                "map_odom_age_sec",
                "map_odom_x",
                "map_odom_y",
                "map_odom_yaw_rad",
                "odom_base_stamp_sec",
                "odom_base_age_sec",
                "odom_base_x",
                "odom_base_y",
                "odom_base_yaw_rad",
                "odom_footprint_stamp_sec",
                "odom_footprint_age_sec",
                "odom_footprint_x",
                "odom_footprint_y",
                "odom_footprint_yaw_rad",
                "cmd_vel_nav_age_sec",
                "cmd_vel_nav_linear_x",
                "cmd_vel_nav_linear_y",
                "cmd_vel_nav_angular_z",
                "cmd_vel_age_sec",
                "cmd_vel_linear_x",
                "cmd_vel_linear_y",
                "cmd_vel_angular_z",
                "navigate_to_pose_status",
                "compute_path_to_pose_status",
                "follow_path_status",
                "spin_status",
                "backup_status",
                "nav_feedback_age_sec",
                "nav_time_sec",
                "distance_remaining_m",
                "nav_recovery_count",
                "nav_current_x",
                "nav_current_y",
                "nav_current_yaw_rad",
                "plan_stamp_sec",
                "plan_age_sec",
                "plan_rx_gap_sec",
                "plan_pose_count",
                "plan_length_m",
                "plan_end_x",
                "plan_end_y",
                "plan_end_yaw_rad",
                "local_plan_stamp_sec",
                "local_plan_age_sec",
                "local_plan_rx_gap_sec",
                "local_plan_pose_count",
                "local_plan_length_m",
                "local_plan_end_x",
                "local_plan_end_y",
                "local_plan_end_yaw_rad",
                "controller_lifecycle",
                "planner_lifecycle",
                "bt_navigator_lifecycle",
                "localization_status",
            ]
        )
        self.events_writer.writerow(
            ["wall_time_iso", "ros_time_sec", "category", "name", "state", "details_json"]
        )

    def _write_metadata(self, final: bool = False):
        metadata = {
            "created_at": datetime.now(timezone.utc).astimezone().isoformat(),
            "node": self.get_name(),
            "output_dir": str(self.output_dir),
            "sample_period_sec": self.sample_period_sec,
            "tf_stale_threshold_sec": self.tf_stale_threshold_sec,
            "sensor_stale_threshold_sec": self.sensor_stale_threshold_sec,
            "cmd_timeout_sec": self.cmd_timeout_sec,
            "plan_stale_threshold_sec": self.plan_stale_threshold_sec,
            "health_transition_hold_sec": self.health_transition_hold_sec,
            "frames": {
                "map": self.map_frame,
                "odom": self.odom_frame,
                "base": self.base_frame,
                "base_footprint": self.base_footprint_frame,
            },
            "topics": {
                "cloud": self.cloud_topic,
                "odom": self.odom_topic,
                "cmd_vel_nav": self.cmd_vel_nav_topic,
                "cmd_vel": self.cmd_vel_topic,
                "goal": self.goal_topic,
                "localization_status": self.localization_status_topic,
                "bevplace_status": self.bevplace_status_topic,
                "bevplace_verifier_status": self.bevplace_verifier_status_topic,
                "bevplace_seed": self.bevplace_seed_topic,
                "navigate_to_pose_feedback": "/navigate_to_pose/_action/feedback",
            },
        }
        if final:
            metadata["finished_at"] = datetime.now(timezone.utc).astimezone().isoformat()
            metadata["samples"] = self.sample_index
            metadata["action_counters"] = self.action_counters
            metadata["publisher_snapshots"] = {
                topic: list(snapshot) for topic, snapshot in self.publisher_snapshots.items()
            }
        self.summary_path.write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _wall_time_iso(self) -> str:
        return datetime.now(timezone.utc).astimezone().isoformat(timespec="milliseconds")

    def _event(self, category: str, name: str, state: str, details=None):
        self.events_writer.writerow(
            [
                self._wall_time_iso(),
                f"{self._now_sec():.9f}",
                category,
                name,
                state,
                json.dumps(details or {}, ensure_ascii=False, separators=(",", ":")),
            ]
        )

    def _cloud_callback(self, msg: PointCloud2):
        self.cloud.update(msg.header.stamp, self._now_sec())

    def _odom_callback(self, msg: Odometry):
        self.odom.update(msg.header.stamp, self._now_sec())

    def _cmd_vel_nav_callback(self, msg: Twist):
        self.cmd_vel_nav.update(msg, self._now_sec())

    def _cmd_vel_callback(self, msg: Twist):
        self.cmd_vel.update(msg, self._now_sec())

    def _goal_callback(self, msg: PoseStamped):
        self._event(
            "GOAL",
            "goal_pose",
            "RECEIVED",
            {
                "stamp_sec": stamp_to_sec(msg.header.stamp),
                "frame": msg.header.frame_id,
                "x": msg.pose.position.x,
                "y": msg.pose.position.y,
                "yaw_rad": quaternion_yaw(msg.pose.orientation),
            },
        )

    def _plan_callback(self, msg: NavPath):
        self.global_plan.update_path(msg, self._now_sec())
        self._record_plan_endpoint_event("global_plan", self.global_plan)

    def _local_plan_callback(self, msg: NavPath):
        self.local_plan.update_path(msg, self._now_sec())
        self._record_plan_endpoint_event("local_plan", self.local_plan)

    def _record_plan_endpoint_event(self, name: str, tracker: PathTracker):
        endpoint_key = tracker.endpoint_key()
        attribute = f"{name}_endpoint_key"
        previous = getattr(self, attribute)
        if previous == endpoint_key:
            return
        setattr(self, attribute, endpoint_key)
        self._event(
            "PLAN",
            name,
            "UPDATED" if endpoint_key is not None else "EMPTY",
            {
                "frame": self.map_frame,
                "pose_count": tracker.pose_count,
                "length_m": tracker.length_m if math.isfinite(tracker.length_m) else None,
                "start_x": tracker.start_x if math.isfinite(tracker.start_x) else None,
                "start_y": tracker.start_y if math.isfinite(tracker.start_y) else None,
                "end_x": tracker.end_x if math.isfinite(tracker.end_x) else None,
                "end_y": tracker.end_y if math.isfinite(tracker.end_y) else None,
                "end_yaw_rad": tracker.end_yaw_rad if math.isfinite(tracker.end_yaw_rad) else None,
            },
        )

    def _navigate_feedback_callback(self, msg: NavigateToPose.Impl.FeedbackMessage):
        now_sec = self._now_sec()
        previous_recovery_count = self.navigation_feedback.recovery_count
        self.navigation_feedback.update(msg, now_sec)
        if self.navigation_feedback.recovery_count != previous_recovery_count:
            self._event(
                "NAVIGATION",
                "recovery_count",
                "CHANGED",
                {
                    "previous": previous_recovery_count,
                    "current": self.navigation_feedback.recovery_count,
                    "distance_remaining_m": self.navigation_feedback.distance_remaining_m,
                    "navigation_time_sec": self.navigation_feedback.navigation_time_sec,
                },
            )

    def _localization_callback(self, msg: String):
        now_sec = self._now_sec()
        self.localization_status = msg.data
        brief = self._localization_status_brief(msg.data)
        if brief != self.localization_brief:
            self.localization_brief = brief
            self.last_localization_detail_sec = now_sec
            self._event("LOCALIZATION", "status", "CHANGED", {"brief": brief, "message": msg.data})
        elif now_sec - self.last_localization_detail_sec >= self.localization_detail_period_sec:
            self.last_localization_detail_sec = now_sec
            self._event("LOCALIZATION", "status", "PERIODIC", {"brief": brief, "message": msg.data})

    @staticmethod
    def _localization_status_brief(message: str) -> str:
        """去掉逐帧质量数值，仅保留定位状态机含义以避免 10 Hz CSV 膨胀。"""
        tokens = message.split()
        if not tokens:
            return ""
        selected = []
        for token in tokens:
            if token in {"accept", "reject", "waiting_for_local_submap", "pending_initial_localization"}:
                selected.append(token)
            elif token.startswith(("source=", "mode=", "candidate=", "reason=")):
                selected.append(token)
        return " ".join(selected) if selected else tokens[0]

    def _component_status_callback(self, name: str, msg: String):
        if self.component_statuses.get(name) == msg.data:
            return
        self.component_statuses[name] = msg.data
        self._event("BEVPLACE", name, "CHANGED", {"message": msg.data})

    def _bevplace_seed_callback(self, msg: PoseWithCovarianceStamped):
        self._event(
            "BEVPLACE",
            "local_tracking_seed",
            "RECEIVED",
            {
                "stamp_sec": stamp_to_sec(msg.header.stamp),
                "frame": msg.header.frame_id,
                "x": msg.pose.pose.position.x,
                "y": msg.pose.pose.position.y,
                "yaw_rad": quaternion_yaw(msg.pose.pose.orientation),
            },
        )

    def _action_status_callback(self, name: str, msg: GoalStatusArray):
        if not msg.status_list:
            return
        counters = self.action_counters.setdefault(name, {})
        # status_list 可同时包含新 Goal 和已取消的旧 Goal。必须逐 UUID 检查，
        # 不能只看时间戳最新项，否则新 Goal 会遮蔽旧 Goal 的 CANCELED/ABORTED。
        for item in msg.status_list:
            item_uuid = bytes(item.goal_info.goal_id.uuid).hex()
            item_status = int(item.status)
            item_stamp = stamp_to_sec(item.goal_info.stamp)
            goal_key = (name, item_uuid)
            previous_goal_status = self.action_goal_states.get(goal_key)
            if previous_goal_status == item_status:
                continue
            self.action_goal_states[goal_key] = item_status
            if item_status == GoalStatus.STATUS_EXECUTING:
                counters["started"] = counters.get("started", 0) + 1
            if item_status not in {
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }:
                continue
            terminal_name = STATUS_NAMES.get(item_status, str(item_status))
            counters[terminal_name.lower()] = counters.get(terminal_name.lower(), 0) + 1
            if name == "navigate_to_pose":
                self._event(
                    "NAVIGATION",
                    "goal_result",
                    terminal_name,
                    {
                        "goal_uuid": item_uuid,
                        "goal_stamp_sec": item_stamp,
                        "distance_remaining_m": (
                            self.navigation_feedback.distance_remaining_m
                            if math.isfinite(self.navigation_feedback.distance_remaining_m)
                            else None
                        ),
                        "navigation_time_sec": (
                            self.navigation_feedback.navigation_time_sec
                            if math.isfinite(self.navigation_feedback.navigation_time_sec)
                            else None
                        ),
                        "recovery_count": self.navigation_feedback.recovery_count,
                        "plan_end_x": self.global_plan.end_x if math.isfinite(self.global_plan.end_x) else None,
                        "plan_end_y": self.global_plan.end_y if math.isfinite(self.global_plan.end_y) else None,
                    },
                )
            # 正常 1 Hz 重规划会制造大量内部 CANCELED/SUCCEEDED；
            # 仅 ABORTED 立即保留，其余终态在周期汇总中记录计数。
            elif item_status == GoalStatus.STATUS_ABORTED:
                details = {"goal_uuid": item_uuid, "goal_stamp_sec": item_stamp}
                if name == "follow_path":
                    # Humble 的 nav2_msgs/action/FollowPath Result 只有 std_msgs/Empty，
                    # status 旁路无法得到新版 Nav2 才提供的 error_code/error_msg。
                    # 因此同时固化 action 状态、控制现场和最近 controller ROSOUT，
                    # 避免把 STATUS_ABORTED(6) 误当成控制器内部错误码。
                    now_sec = self._now_sec()
                    controller_rosouts = [
                        record
                        for logger_name, record in self.latest_rosout_by_logger.items()
                        if "controller_server" in logger_name
                    ]
                    recent_rosout = max(controller_rosouts, default=None, key=lambda x: x[0])
                    details.update(
                        {
                            "action_status_code": item_status,
                            "action_status_name": terminal_name,
                            "error_code": None,
                            "error_msg": None,
                            "result_interface": "std_msgs/Empty",
                            "result_interface_has_error_fields": False,
                            "diagnostic_message": (
                                "Humble FollowPath Result 未定义 error_code/error_msg；"
                                "请结合本事件控制现场和 controller_rosout 判断。"
                            ),
                            "cmd_vel_nav_linear_x": self.cmd_vel_nav.linear_x,
                            "cmd_vel_nav_angular_z": self.cmd_vel_nav.angular_z,
                            "cmd_vel_linear_x": self.cmd_vel.linear_x,
                            "cmd_vel_angular_z": self.cmd_vel.angular_z,
                            "cmd_vel_nav_age_sec": finite_or_none(
                                self.cmd_vel_nav.age(now_sec)
                            ),
                            "cmd_vel_age_sec": finite_or_none(self.cmd_vel.age(now_sec)),
                            "distance_remaining_m": finite_or_none(
                                self.navigation_feedback.distance_remaining_m
                            ),
                            "plan_age_sec": finite_or_none(self.global_plan.age(now_sec)),
                            "local_plan_age_sec": finite_or_none(
                                self.local_plan.age(now_sec)
                            ),
                        }
                    )
                    if recent_rosout is not None and now_sec - recent_rosout[0] <= 2.0:
                        details.update(
                            {
                                "controller_rosout_age_sec": now_sec - recent_rosout[0],
                                "controller_rosout_level": recent_rosout[1],
                                "controller_rosout": recent_rosout[2],
                            }
                        )
                self._event(
                    "ACTION_RESULT" if name == "follow_path" else "ACTION_TERMINAL",
                    name,
                    terminal_name,
                    details,
                )

        latest = max(
            msg.status_list,
            key=lambda item: stamp_to_sec(item.goal_info.stamp),
        )
        uuid = bytes(latest.goal_info.goal_id.uuid).hex()
        status = int(latest.status)
        goal_stamp = stamp_to_sec(latest.goal_info.stamp)
        previous = self.action_states.get(name)
        current = (uuid, status, goal_stamp)
        self.action_states[name] = current

        # 顶层 NavigateToPose 的每次状态变化都是任务级事件；内部重规划 action 则只记录终态。
        if name == "navigate_to_pose" and previous != current:
            self._event(
                "ACTION",
                name,
                STATUS_NAMES.get(status, str(status)),
                {"goal_uuid": uuid, "goal_stamp_sec": goal_stamp},
            )

    def _rosout_callback(self, msg: Log):
        if any(token in msg.name for token in self.rosout_logger_filters):
            self.latest_rosout_by_logger[msg.name] = (
                self._now_sec(), int(msg.level), msg.msg
            )
        if int(msg.level) < self.rosout_min_level:
            return
        if not any(token in msg.name for token in self.rosout_logger_filters):
            return
        now_sec = self._now_sec()
        key = (msg.name, msg.msg)
        previous = self.rosout_last_seen.get(key, -math.inf)
        if now_sec - previous < self.rosout_dedupe_sec:
            return
        self.rosout_last_seen[key] = now_sec
        record = self.rosout_repeats.get(key)
        if record is None:
            self.rosout_repeats[key] = {
                "count": 1,
                "first_sec": now_sec,
                "last_sec": now_sec,
                "last_report_sec": now_sec,
                "level": int(msg.level),
                "file": msg.file,
                "line": msg.line,
                "function": msg.function,
            }
            self._event(
                "ROSOUT",
                msg.name,
                str(msg.level),
                {"message": msg.msg, "file": msg.file, "line": msg.line, "function": msg.function},
            )
            return
        record["count"] = int(record["count"]) + 1
        record["last_sec"] = now_sec
        if now_sec - float(record["last_report_sec"]) >= self.rosout_repeat_report_sec:
            record["last_report_sec"] = now_sec
            self._event(
                "ROSOUT",
                msg.name,
                "REPEATED",
                {
                    "message": msg.msg,
                    "count": int(record["count"]),
                    "first_sec": float(record["first_sec"]),
                    "last_sec": now_sec,
                },
            )

    def _lookup_transform(self, parent: str, child: str):
        try:
            transform = self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
        except TransformException:
            return (math.nan,) * 5
        stamp_sec = stamp_to_sec(transform.header.stamp)
        now_sec = self._now_sec()
        age_sec = now_sec - stamp_sec if stamp_sec > 0.0 else math.nan
        translation = transform.transform.translation
        yaw = quaternion_yaw(transform.transform.rotation)
        return stamp_sec, age_sec, translation.x, translation.y, yaw

    def _update_health_state(self, name: str, state: str, details=None):
        previous = self.health_states.get(name)
        now_sec = self._now_sec()
        if previous is None:
            self.health_states[name] = state
            self.health_state_since[name] = now_sec
            self._event("HEALTH", name, state, details)
            return
        if previous == state:
            self.health_pending.pop(name, None)
            return
        pending = self.health_pending.get(name)
        if pending is None or pending[0] != state:
            self.health_pending[name] = (state, now_sec, details)
            return
        if now_sec - pending[1] < self.health_transition_hold_sec:
            return
        previous_since = self.health_state_since.get(name, now_sec)
        self.health_states[name] = state
        self.health_state_since[name] = now_sec
        self.health_pending.pop(name, None)
        event_details = dict(details or {})
        event_details.update(
            {
                "previous_state": previous,
                "previous_duration_sec": now_sec - previous_since,
                "hold_sec": self.health_transition_hold_sec,
            }
        )
        self._event("HEALTH", name, state, event_details)

    def _classify_age(self, name: str, age_sec: float, threshold: float):
        if not math.isfinite(age_sec):
            self._update_health_state(name, "MISSING")
        elif age_sec > threshold:
            self._update_health_state(name, "STALE", {"age_sec": age_sec, "threshold_sec": threshold})
        else:
            self._update_health_state(name, "FRESH", {"age_sec": age_sec})

    def _classify_cmd(self, name: str, tracker: TwistTracker, now_sec: float):
        age_sec = tracker.age(now_sec)
        if not math.isfinite(age_sec) or age_sec > self.cmd_timeout_sec:
            self._update_health_state(
                name,
                "TIMEOUT",
                {
                    "age_sec": age_sec if math.isfinite(age_sec) else None,
                    "timeout_sec": self.cmd_timeout_sec,
                },
            )
            return
        magnitude = max(abs(tracker.linear_x), abs(tracker.linear_y), abs(tracker.angular_z))
        state = "NONZERO" if magnitude > self.nonzero_cmd_threshold else "ZERO"
        self._update_health_state(
            name,
            state,
            {
                "age_sec": age_sec,
                "linear_x": tracker.linear_x,
                "linear_y": tracker.linear_y,
                "angular_z": tracker.angular_z,
            },
        )

    def _action_state_name(self, name: str) -> str:
        value = self.action_states.get(name)
        return "" if value is None else STATUS_NAMES.get(value[1], str(value[1]))

    @staticmethod
    def _publisher_label(info) -> str:
        endpoint = f"{info.node_namespace.rstrip('/')}/{info.node_name}".replace("//", "/")
        return f"{endpoint}|{info.topic_type}"

    def _poll_publishers(self):
        for topic in (self.cmd_vel_nav_topic, self.cmd_vel_topic, self.odom_topic, self.cloud_topic):
            try:
                snapshot = tuple(sorted(self._publisher_label(info) for info in self.get_publishers_info_by_topic(topic)))
            except Exception as error:  # noqa: BLE001 - 图查询失败不能停止诊断
                self._event("GRAPH", "publishers", "QUERY_ERROR", {"topic": topic, "error": str(error)})
                continue
            if self.publisher_snapshots.get(topic) != snapshot:
                self.publisher_snapshots[topic] = snapshot
                self._event("GRAPH", "publishers", "CHANGED", {"topic": topic, "publishers": list(snapshot)})

    def _report_action_summaries(self, now_sec: float, force: bool = False):
        if not force and now_sec - self.last_action_summary_sec < self.action_summary_period_sec:
            return
        self.last_action_summary_sec = now_sec
        for name, counters in self.action_counters.items():
            previous = self.action_counter_reported.setdefault(name, {})
            delta = {
                key: value - previous.get(key, 0)
                for key, value in counters.items()
                if value != previous.get(key, 0)
            }
            if delta:
                self._event("ACTION_SUMMARY", name, "DELTA", {"counts": delta, "total": counters})
                self.action_counter_reported[name] = dict(counters)

    def _sample(self):
        now_sec = self._now_sec()
        self._report_action_summaries(now_sec)
        map_odom = self._lookup_transform(self.map_frame, self.odom_frame)
        odom_base = self._lookup_transform(self.odom_frame, self.base_frame)
        odom_footprint = self._lookup_transform(self.odom_frame, self.base_footprint_frame)

        cloud_age = self.cloud.age(now_sec)
        odom_age = self.odom.age(now_sec)
        plan_age = self.global_plan.age(now_sec)
        local_plan_age = self.local_plan.age(now_sec)
        self._classify_age("cloud", cloud_age, self.sensor_stale_threshold_sec)
        self._classify_age("odom", odom_age, self.sensor_stale_threshold_sec)
        self._classify_age("global_plan", plan_age, self.plan_stale_threshold_sec)
        self._classify_age("local_plan", local_plan_age, self.plan_stale_threshold_sec)
        self._classify_age("map_to_odom", map_odom[1], self.tf_stale_threshold_sec)
        self._classify_age("odom_to_base", odom_base[1], self.tf_stale_threshold_sec)
        self._classify_age("odom_to_base_footprint", odom_footprint[1], self.tf_stale_threshold_sec)
        self._classify_cmd("cmd_vel_nav", self.cmd_vel_nav, now_sec)
        self._classify_cmd("cmd_vel", self.cmd_vel, now_sec)

        self.timeseries_writer.writerow(
            [
                self.sample_index,
                self._wall_time_iso(),
                f"{now_sec:.9f}",
                finite_or_empty(self.cloud.stamp_sec),
                finite_or_empty(cloud_age),
                finite_or_empty(self.cloud.receive_gap_sec),
                finite_or_empty(self.odom.stamp_sec),
                finite_or_empty(odom_age),
                finite_or_empty(self.odom.receive_gap_sec),
                *[finite_or_empty(v) for v in map_odom],
                *[finite_or_empty(v) for v in odom_base],
                *[finite_or_empty(v) for v in odom_footprint],
                finite_or_empty(self.cmd_vel_nav.age(now_sec)),
                f"{self.cmd_vel_nav.linear_x:.9f}",
                f"{self.cmd_vel_nav.linear_y:.9f}",
                f"{self.cmd_vel_nav.angular_z:.9f}",
                finite_or_empty(self.cmd_vel.age(now_sec)),
                f"{self.cmd_vel.linear_x:.9f}",
                f"{self.cmd_vel.linear_y:.9f}",
                f"{self.cmd_vel.angular_z:.9f}",
                self._action_state_name("navigate_to_pose"),
                self._action_state_name("compute_path_to_pose"),
                self._action_state_name("follow_path"),
                self._action_state_name("spin"),
                self._action_state_name("backup"),
                finite_or_empty(self.navigation_feedback.age(now_sec)),
                finite_or_empty(self.navigation_feedback.navigation_time_sec),
                finite_or_empty(self.navigation_feedback.distance_remaining_m),
                self.navigation_feedback.recovery_count,
                finite_or_empty(self.navigation_feedback.current_x),
                finite_or_empty(self.navigation_feedback.current_y),
                finite_or_empty(self.navigation_feedback.current_yaw_rad),
                finite_or_empty(self.global_plan.stamp_sec),
                finite_or_empty(plan_age),
                finite_or_empty(self.global_plan.receive_gap_sec),
                self.global_plan.pose_count,
                finite_or_empty(self.global_plan.length_m),
                finite_or_empty(self.global_plan.end_x),
                finite_or_empty(self.global_plan.end_y),
                finite_or_empty(self.global_plan.end_yaw_rad),
                finite_or_empty(self.local_plan.stamp_sec),
                finite_or_empty(local_plan_age),
                finite_or_empty(self.local_plan.receive_gap_sec),
                self.local_plan.pose_count,
                finite_or_empty(self.local_plan.length_m),
                finite_or_empty(self.local_plan.end_x),
                finite_or_empty(self.local_plan.end_y),
                finite_or_empty(self.local_plan.end_yaw_rad),
                self.lifecycle_states.get("controller_server", ""),
                self.lifecycle_states.get("planner_server", ""),
                self.lifecycle_states.get("bt_navigator", ""),
                self.localization_brief,
            ]
        )
        self.sample_index += 1

    def _poll_lifecycle_states(self):
        for name, client in self.lifecycle_clients.items():
            future = self.lifecycle_futures.get(name)
            if future is not None and not future.done():
                continue
            if future is not None and future.done():
                try:
                    result = future.result()
                    state = result.current_state.label
                    if self.lifecycle_states.get(name) != state:
                        self.lifecycle_states[name] = state
                        self._event("LIFECYCLE", name, state.upper())
                except Exception as error:  # noqa: BLE001 - 诊断节点必须继续运行
                    self._event("LIFECYCLE", name, "QUERY_ERROR", {"error": str(error)})
                self.lifecycle_futures[name] = None
            if self.lifecycle_futures.get(name) is None and client.service_is_ready():
                self.lifecycle_futures[name] = client.call_async(GetState.Request())

    def _flush(self):
        self.timeseries_file.flush()
        self.events_file.flush()

    def _emit_rosout_summaries(self):
        for (logger_name, message), record in self.rosout_repeats.items():
            if int(record["count"]) <= 1:
                continue
            self._event(
                "ROSOUT",
                logger_name,
                "REPEATED_FINAL",
                {
                    "message": message,
                    "count": int(record["count"]),
                    "first_sec": float(record["first_sec"]),
                    "last_sec": float(record["last_sec"]),
                },
            )

    def destroy_node(self):
        try:
            self._report_action_summaries(self._now_sec(), force=True)
            self._emit_rosout_summaries()
            self._event("LOGGER", "logger_stopped", "STOPPED", {"samples": self.sample_index})
            self._write_metadata(final=True)
            self._flush()
            self.timeseries_file.close()
            self.events_file.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node: Optional[Nav2DiagnosticsLogger] = None
    try:
        node = Nav2DiagnosticsLogger()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                # ros2 launch 与 timeout 可能连续发送 SIGINT，日志文件此时已经 flush/close。
                pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
