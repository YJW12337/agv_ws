#!/usr/bin/env python3
"""BEVPlace++ 实验版在线召回节点。

这个节点把 BEVPlace++ 接到“候选召回 + 粗位姿生成”这一层。
优先使用官方 local_feat RANSAC 初值；RANSAC 失败时仍可把全局描述子候选交给
C++ verifier，用对应关键帧点云和多 yaw small_gicp 完成最终位姿估计。
"""

from __future__ import annotations

import csv
import math
import sys
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Deque, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, Int64MultiArray, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from RANSAC import rigidRansac


@dataclass
class FrameRecord:
    stamp: Time
    odom_t_lidar: np.ndarray
    points_odom: np.ndarray


@dataclass
class DatabaseEntry:
    keyframe_id: int
    image_name: str
    map_t_lidar: np.ndarray
    descriptor: np.ndarray
    image: np.ndarray
    local_feat: Optional[np.ndarray] = None


@dataclass
class CandidateResult:
    entry: DatabaseEntry
    descriptor_distance: float
    ransac_inliers: int
    ransac_ratio: float
    db_t_query: np.ndarray
    map_t_lidar: np.ndarray
    map_t_odom: np.ndarray
    initial_source: str


def quaternion_to_matrix(q_xyzw: Sequence[float]) -> np.ndarray:
    x, y, z, w = q_xyzw
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matrix_to_quaternion_xyzw(rotation: np.ndarray) -> np.ndarray:
    m = rotation.astype(np.float64)
    trace = float(np.trace(m))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2, 1] - m[1, 2]) / s
        qy = (m[0, 2] - m[2, 0]) / s
        qz = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(max(1.0 + m[0, 0] - m[1, 1] - m[2, 2], 1e-12)) * 2.0
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(max(1.0 + m[1, 1] - m[0, 0] - m[2, 2], 1e-12)) * 2.0
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(max(1.0 + m[2, 2] - m[0, 0] - m[1, 1], 1e-12)) * 2.0
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    return q / max(float(np.linalg.norm(q)), 1e-12)


def homogeneous(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def transform_points(transform: np.ndarray, points: np.ndarray) -> np.ndarray:
    if points.size == 0:
        return points.reshape(0, 3)
    return points @ transform[:3, :3].T + transform[:3, 3].reshape(1, 3)


def yaw_from_transform(transform: np.ndarray) -> float:
    return math.atan2(float(transform[1, 0]), float(transform[0, 0]))


def planar_transform(x: float, y: float, yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return homogeneous(
        np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64),
        np.array([x, y, 0.0], dtype=np.float64),
    )


def pose_msg_from_transform(transform: np.ndarray) -> Pose:
    pose = Pose()
    quat = matrix_to_quaternion_xyzw(transform[:3, :3])
    pose.position.x = float(transform[0, 3])
    pose.position.y = float(transform[1, 3])
    pose.position.z = float(transform[2, 3])
    pose.orientation.x = float(quat[0])
    pose.orientation.y = float(quat[1])
    pose.orientation.z = float(quat[2])
    pose.orientation.w = float(quat[3])
    return pose


def transform_from_tf(msg: TransformStamped) -> np.ndarray:
    trans = msg.transform.translation
    rot = msg.transform.rotation
    return homogeneous(
        quaternion_to_matrix([rot.x, rot.y, rot.z, rot.w]),
        np.array([trans.x, trans.y, trans.z], dtype=np.float64),
    )


def normalize_descriptors(desc: np.ndarray) -> np.ndarray:
    desc = desc.astype(np.float32, copy=False)
    norms = np.linalg.norm(desc, axis=1, keepdims=True)
    norms[norms <= 1e-12] = 1.0
    return desc / norms


def load_trusted_checkpoint(torch, checkpoint_path: Path, map_location: str):
    """兼容 PyTorch 2.6+ 的 weights_only 默认值变化，加载本地可信 checkpoint。"""
    try:
        return torch.load(str(checkpoint_path), map_location=map_location)
    except TypeError:
        return torch.load(str(checkpoint_path), map_location=map_location)
    except Exception as exc:
        if "Weights only load failed" not in str(exc):
            raise
        return torch.load(str(checkpoint_path), map_location=map_location, weights_only=False)


def pointcloud2_xyz(msg: PointCloud2) -> np.ndarray:
    points = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
    if isinstance(points, np.ndarray):
        if points.dtype.names:
            xyz = np.column_stack((points["x"], points["y"], points["z"]))
        else:
            xyz = np.asarray(points, dtype=np.float32)[:, :3]
    else:
        xyz = np.array(list(points), dtype=np.float32)
        if xyz.ndim == 1:
            xyz = xyz.reshape(-1, 3)
    return xyz.astype(np.float32, copy=False)


def voxel_downsample(points: np.ndarray, leaf_size: float) -> np.ndarray:
    if leaf_size <= 0.0 or points.shape[0] == 0:
        return points
    keys = np.floor(points / leaf_size).astype(np.int32)
    _, unique_indices = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(unique_indices)]


def voxel_downsample_centroid(points: np.ndarray, leaf_size: float) -> np.ndarray:
    """按 PCL VoxelGrid 的质心语义降采样，仅用于传给 small_gicp 的副本。"""
    if leaf_size <= 0.0 or points.shape[0] == 0:
        return points.astype(np.float32, copy=False)
    keys = np.floor(points / leaf_size).astype(np.int32)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    counts = np.bincount(inverse).astype(np.float64)
    centroids = np.empty((counts.shape[0], 3), dtype=np.float64)
    for axis in range(3):
        centroids[:, axis] = np.bincount(inverse, weights=points[:, axis]) / counts
    return centroids.astype(np.float32)


def prepare_registration_points(
    points: np.ndarray,
    leaf_size: float,
    enable_range_filter: bool,
    min_range: float,
    max_range: float,
    enable_z_filter: bool,
    min_z: float,
    max_z: float,
) -> np.ndarray:
    """复现 C++ verifier 原有的 range/z 过滤和 VoxelGrid 顺序。"""
    if points.size == 0:
        return points.reshape(0, 3).astype(np.float32, copy=False)
    mask = np.isfinite(points).all(axis=1)
    if enable_range_filter:
        range_sq = points[:, 0] * points[:, 0] + points[:, 1] * points[:, 1]
        mask &= range_sq >= min_range * min_range
        mask &= range_sq <= max_range * max_range
    if enable_z_filter:
        mask &= points[:, 2] >= min_z
        mask &= points[:, 2] <= max_z
    filtered = points[mask].astype(np.float32, copy=False)
    return voxel_downsample_centroid(filtered, leaf_size)


def filter_bev_points(points: np.ndarray, variant: str, ceiling_z: float, ground_min_z: float, ground_max_z: float) -> np.ndarray:
    if points.size == 0:
        return points.reshape(0, 3)
    mask = np.isfinite(points).all(axis=1)
    if variant in ("B_no_ceiling", "C_no_ground_no_ceiling"):
        mask &= points[:, 2] <= ceiling_z
    if variant == "C_no_ground_no_ceiling":
        ground = (points[:, 2] >= ground_min_z) & (points[:, 2] <= ground_max_z)
        mask &= ~ground
    return points[mask]


def bev_image(points: np.ndarray, range_m: float, resolution_m: float) -> np.ndarray:
    image_size = int(math.floor((2.0 * range_m) / resolution_m)) + 1
    image = np.zeros((image_size, image_size), dtype=np.uint16)
    if points.size == 0:
        return image.astype(np.uint8)

    finite = np.isfinite(points).all(axis=1)
    cropped = points[
        finite
        & (np.abs(points[:, 0]) <= range_m)
        & (np.abs(points[:, 1]) <= range_m)
        & (np.abs(points[:, 2]) <= range_m)
    ]
    if cropped.size == 0:
        return image.astype(np.uint8)

    max_index = int(math.floor(range_m / resolution_m))
    cols = max_index - np.floor(cropped[:, 1] / resolution_m).astype(np.int32)
    rows = max_index - np.floor(cropped[:, 0] / resolution_m).astype(np.int32)
    valid = (rows >= 0) & (rows < image_size) & (cols >= 0) & (cols < image_size)
    np.add.at(image, (rows[valid], cols[valid]), 1)
    image = np.minimum(image * 10, 255).astype(np.uint8)
    max_value = int(image.max())
    if max_value > 0:
        image = (image.astype(np.float32) / max_value * 255.0).astype(np.uint8)
    return image


def pixel_to_xy(points_uv: np.ndarray, range_m: float, resolution_m: float) -> np.ndarray:
    max_index = int(math.floor(range_m / resolution_m))
    cols = points_uv[:, 0]
    rows = points_uv[:, 1]
    x = (max_index - rows) * resolution_m
    y = (max_index - cols) * resolution_m
    return np.column_stack((x, y)).astype(np.float64)


def rigid_2d_from_pairs(source_xy: np.ndarray, target_xy: np.ndarray) -> Optional[np.ndarray]:
    if source_xy.shape[0] < 2:
        return None
    source_mean = source_xy.mean(axis=0, keepdims=True)
    target_mean = target_xy.mean(axis=0, keepdims=True)
    source_centered = source_xy - source_mean
    target_centered = target_xy - target_mean
    u, _, vt = np.linalg.svd(source_centered.T @ target_centered)
    rot = vt.T @ u.T
    if np.linalg.det(rot) < 0.0:
        vt[-1, :] *= -1.0
        rot = vt.T @ u.T
    trans = target_mean.reshape(2) - rot @ source_mean.reshape(2)
    out = np.eye(3, dtype=np.float64)
    out[:2, :2] = rot
    out[:2, 2] = trans
    return out


class BevplaceRelocalizationNode(Node):
    def __init__(self) -> None:
        super().__init__("bevplace_relocalization_node")
        self.declare_parameters(
            "",
            [
                ("session_dir", "mapping_sessions/2026-06-12_15-29-00"),
                ("bev_database_dir", "bevplace_prepared_accum2/A_all"),
                ("descriptors_file", "descriptors_bevplace.npz"),
                ("checkpoint", "CNN_weight/model_best.pth.tar"),
                ("pointcloud_topic", "/cloud_registered_imu"),
                ("map_frame", "map"),
                ("odom_frame", "odom"),
                ("lidar_frame", "imu_link"),
                ("local_submap_duration_sec", 3.0),
                ("local_submap_radius_m", 18.0),
                ("local_submap_voxel_leaf_size", 0.20),
                ("min_accumulated_frames", 3),
                ("max_accumulated_frames", 30),
                ("relocalization_period_sec", 2.0),
                ("auto_retry_until_localized", True),
                ("retry_translation_m", 0.50),
                ("retry_yaw_deg", 10.0),
                ("stationary_retry_period_sec", 6.0),
                ("verifier_result_timeout_sec", 30.0),
                ("use_latest_tf_on_extrapolation", True),
                ("bev_variant", "A_all"),
                ("bev_range_m", 40.0),
                ("bev_resolution_m", 0.4),
                ("ceiling_z_m", 1.8),
                ("ground_z_min_m", -0.45),
                ("ground_z_max_m", 0.10),
                ("top_k_candidates", 10),
                ("max_descriptor_distance", 1.0),
                ("enable_odom_local_search", True),
                ("local_search_radius_m", 15.0),
                ("local_search_fallback_to_global", True),
                ("fast_threshold", 20),
                ("max_local_feature_matches", 512),
                ("min_ransac_inliers", 12),
                ("min_ransac_inlier_ratio", 0.20),
                ("enable_descriptor_gicp_fallback", True),
                ("descriptor_gicp_fallback_top_k", 3),
                # 仅对发给 verifier 的副本预处理；完整点云仍用于 A_all query。
                ("verifier_source_voxel_leaf_size", 0.40),
                ("verifier_source_enable_range_filter", True),
                ("verifier_source_min_range_m", 1.0),
                ("verifier_source_max_range_m", 24.0),
                ("verifier_source_enable_z_filter", True),
                ("verifier_source_min_z_m", -0.8),
                ("verifier_source_max_z_m", 2.4),
                ("publish_map_to_odom", False),
                ("allow_unverified_publish", False),
                ("status_topic", "/fastlio_nav2/bevplace/status"),
                ("candidates_topic", "/fastlio_nav2/bevplace/candidates"),
                ("candidate_ids_topic", "/fastlio_nav2/bevplace/candidate_ids"),
                ("source_cloud_topic", "/fastlio_nav2/bevplace/source_cloud"),
                ("verifier_status_topic", "/fastlio_nav2/bevplace/verifier/status"),
                ("local_tracking_status_topic", "/fastlio_nav2/bevplace/local_tracking/status"),
                ("require_local_tracking_accept", False),
                ("enable_hibernate_after_localized", True),
                ("lost_tracking_trigger_keywords", ["switch_mode mode=GLOBAL_RECOVERY"]),
            ],
        )
        self.session_dir = Path(self.get_parameter("session_dir").value)
        self.bev_database_dir = self.resolve_path(self.get_parameter("bev_database_dir").value)
        self.descriptors_file = self.resolve_path(self.get_parameter("descriptors_file").value, base=self.bev_database_dir)
        self.checkpoint = Path(str(self.get_parameter("checkpoint").value))
        self.pointcloud_topic = str(self.get_parameter("pointcloud_topic").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.lidar_frame = str(self.get_parameter("lidar_frame").value)
        self.local_submap_duration_sec = float(self.get_parameter("local_submap_duration_sec").value)
        self.local_submap_radius_m = float(self.get_parameter("local_submap_radius_m").value)
        self.local_submap_voxel_leaf_size = float(self.get_parameter("local_submap_voxel_leaf_size").value)
        self.min_accumulated_frames = int(self.get_parameter("min_accumulated_frames").value)
        self.max_accumulated_frames = int(self.get_parameter("max_accumulated_frames").value)
        self.auto_retry_until_localized = bool(self.get_parameter("auto_retry_until_localized").value)
        self.retry_translation_m = float(self.get_parameter("retry_translation_m").value)
        self.retry_yaw_deg = float(self.get_parameter("retry_yaw_deg").value)
        self.stationary_retry_period_sec = float(
            self.get_parameter("stationary_retry_period_sec").value
        )
        self.verifier_result_timeout_sec = float(self.get_parameter("verifier_result_timeout_sec").value)
        if self.stationary_retry_period_sec <= 0.0:
            raise ValueError("stationary_retry_period_sec 必须大于 0")
        self.use_latest_tf_on_extrapolation = bool(
            self.get_parameter("use_latest_tf_on_extrapolation").value
        )
        self.bev_variant = str(self.get_parameter("bev_variant").value)
        self.bev_range_m = float(self.get_parameter("bev_range_m").value)
        self.bev_resolution_m = float(self.get_parameter("bev_resolution_m").value)
        self.ceiling_z_m = float(self.get_parameter("ceiling_z_m").value)
        self.ground_z_min_m = float(self.get_parameter("ground_z_min_m").value)
        self.ground_z_max_m = float(self.get_parameter("ground_z_max_m").value)
        self.top_k_candidates = int(self.get_parameter("top_k_candidates").value)
        self.max_descriptor_distance = float(self.get_parameter("max_descriptor_distance").value)
        self.enable_odom_local_search = bool(self.get_parameter("enable_odom_local_search").value)
        self.local_search_radius_m = float(self.get_parameter("local_search_radius_m").value)
        self.local_search_fallback_to_global = bool(
            self.get_parameter("local_search_fallback_to_global").value
        )
        self.fast_threshold = int(self.get_parameter("fast_threshold").value)
        self.max_local_feature_matches = int(self.get_parameter("max_local_feature_matches").value)
        self.min_ransac_inliers = int(self.get_parameter("min_ransac_inliers").value)
        self.min_ransac_inlier_ratio = float(self.get_parameter("min_ransac_inlier_ratio").value)
        self.enable_descriptor_gicp_fallback = bool(
            self.get_parameter("enable_descriptor_gicp_fallback").value
        )
        self.descriptor_gicp_fallback_top_k = int(
            self.get_parameter("descriptor_gicp_fallback_top_k").value
        )
        self.verifier_source_voxel_leaf_size = float(
            self.get_parameter("verifier_source_voxel_leaf_size").value
        )
        self.verifier_source_enable_range_filter = bool(
            self.get_parameter("verifier_source_enable_range_filter").value
        )
        self.verifier_source_min_range_m = float(self.get_parameter("verifier_source_min_range_m").value)
        self.verifier_source_max_range_m = float(self.get_parameter("verifier_source_max_range_m").value)
        self.verifier_source_enable_z_filter = bool(
            self.get_parameter("verifier_source_enable_z_filter").value
        )
        self.verifier_source_min_z_m = float(self.get_parameter("verifier_source_min_z_m").value)
        self.verifier_source_max_z_m = float(self.get_parameter("verifier_source_max_z_m").value)
        self.publish_map_to_odom = bool(self.get_parameter("publish_map_to_odom").value)
        self.allow_unverified_publish = bool(self.get_parameter("allow_unverified_publish").value)
        self.require_local_tracking_accept = bool(
            self.get_parameter("require_local_tracking_accept").value
        )
        self.enable_hibernate_after_localized = bool(
            self.get_parameter("enable_hibernate_after_localized").value
        )
        self.lost_tracking_trigger_keywords = list(
            self.get_parameter("lost_tracking_trigger_keywords").value
        )

        self.frames: Deque[FrameRecord] = deque()
        self.database: List[DatabaseEntry] = []
        self.model = None
        self.torch = None
        self.localization_finished = False
        self.has_localized_once = False
        self.cloud_sub_active = True
        self.awaiting_verifier = False
        self.last_attempt_odom_t_lidar: Optional[np.ndarray] = None
        self.last_attempt_stamp: Optional[Time] = None
        self.verifier_wait_started_ns = 0
        self.attempt_count = 0
        self.waiting_motion_status_count = 0
        self.latest_tf_fallback_count = 0

        self.tf_buffer = Buffer(cache_time=Duration(seconds=20))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.cloud_sub = self.create_subscription(PointCloud2, self.pointcloud_topic, self.cloud_callback, sensor_qos)
        self.status_pub = self.create_publisher(String, str(self.get_parameter("status_topic").value), 10)
        self.candidates_pub = self.create_publisher(PoseArray, str(self.get_parameter("candidates_topic").value), 10)
        self.candidate_ids_pub = self.create_publisher(
            Int64MultiArray,
            str(self.get_parameter("candidate_ids_topic").value),
            10,
        )
        verifier_source_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.source_cloud_pub = self.create_publisher(
            PointCloud2,
            str(self.get_parameter("source_cloud_topic").value),
            verifier_source_qos,
        )
        self.verifier_status_sub = self.create_subscription(
            String,
            str(self.get_parameter("verifier_status_topic").value),
            self.verifier_status_callback,
            10,
        )
        self.local_tracking_status_sub = self.create_subscription(
            String,
            str(self.get_parameter("local_tracking_status_topic").value),
            self.local_tracking_status_callback,
            10,
        )
        self.timer = self.create_timer(float(self.get_parameter("relocalization_period_sec").value), self.try_relocalize)

        self.load_model()
        self.load_database()
        self.get_logger().info(
            "BEVPlace++ experimental node ready: "
            f"database={self.bev_database_dir} entries={len(self.database)} "
            f"variant={self.bev_variant} top_k={self.top_k_candidates} "
            f"auto_retry={self.auto_retry_until_localized} publish_map_to_odom={self.publish_map_to_odom}"
        )

    def verifier_status_callback(self, msg: String) -> None:
        text = msg.data
        if "bevplace_verifier accept" in text:
            self.awaiting_verifier = False
            if self.require_local_tracking_accept and "manual_initialpose" not in text:
                self.publish_status(
                    "BEVPlace++全局种子已通过 small_gicp，等待 poses_optimized 局部跟踪接管。"
                    f"详情=[{text}]"
                )
                return
            self.has_localized_once = True
            self.localization_finished = True
            if "manual_initialpose" in text:
                self.publish_status(
                    f"BEVPlace++人工初值定位成功：已建立 map->odom，自动匹配停止。详情=[{text}]"
                )
            else:
                self.publish_status(
                    f"BEVPlace++匹配成功：small_gicp 验证通过，已建立 map->odom。详情=[{text}]"
                )
            if self.enable_hibernate_after_localized:
                self._hibernate()
            return
        if "bevplace_verifier reject" in text and self.awaiting_verifier:
            self.awaiting_verifier = False
            self.publish_status(
                f"BEVPlace++匹配失败：第 {self.attempt_count} 次候选未通过 small_gicp，"
                f"等待 odom 运动或静止重试周期后使用最新点云重试。详情=[{text}]"
            )

    def local_tracking_status_callback(self, msg: String) -> None:
        text = msg.data
        # 检测局部跟踪丢失 → 唤醒 BEVPlace 重新全局搜索
        if not self.cloud_sub_active:
            for keyword in self.lost_tracking_trigger_keywords:
                if keyword in text:
                    self._wakeup()
                    self.publish_status(
                        f"BEVPlace++ 检测到局部跟踪丢失信号 (keyword={keyword})，已触发重新全局搜索。"
                        f"详情=[{text}]"
                    )
                    return
            return

        # TEASER 已在 LOCAL_TRACKING 模式（BEVPlace种子、人工初值、或odom prior自行恢复）
        accepted = (
            "accepted mode=LOCAL_TRACKING" in text
            or "accept source=local_tracking mode=LOCAL_TRACKING" in text
        )
        if not accepted:
            return
        self.awaiting_verifier = False
        self.has_localized_once = True
        self.localization_finished = True
        if "external_initial_pose_accepted" in text:
            source = "BEVPlace++定位种子"
        elif "manual_initial_pose_accepted" in text:
            source = "人工初值"
        else:
            source = "TEASER 局部跟踪（odom prior 恢复）"
        self.publish_status(
            f"{source}已由 poses_optimized 局部跟踪接管，后续定时使用 odom prior + GICP 校正。"
        )
        if self.enable_hibernate_after_localized:
            self._hibernate()

    def moved_since_last_attempt(self, odom_t_lidar: np.ndarray) -> Tuple[bool, float, float]:
        if self.last_attempt_odom_t_lidar is None:
            return True, float("inf"), float("inf")
        delta = np.linalg.inv(self.last_attempt_odom_t_lidar) @ odom_t_lidar
        translation = float(np.linalg.norm(delta[:2, 3]))
        yaw_deg = abs(math.degrees(yaw_from_transform(delta)))
        moved = translation >= self.retry_translation_m or yaw_deg >= self.retry_yaw_deg
        return moved, translation, yaw_deg

    def resolve_path(self, value: str, base: Optional[Path] = None) -> Path:
        path = Path(str(value))
        if path.is_absolute():
            return path
        return (base if base is not None else self.session_dir) / path

    def _hibernate(self) -> None:
        """定位成功后销毁点云订阅，停止消耗 CPU 做无用的点云累积。"""
        if not self.cloud_sub_active:
            return
        self.destroy_subscription(self.cloud_sub)
        self.cloud_sub_active = False
        self.frames.clear()
        self.publish_status(
            "BEVPlace++ 已休眠：定位成功，点云订阅已关闭，等待局部跟踪丢失后自动唤醒。"
        )
        self.get_logger().info("BEVPlace++ hibernated: cloud subscription destroyed")

    def _wakeup(self) -> None:
        """局部跟踪丢失时重新创建点云订阅，开始新一轮全局搜索。"""
        if self.cloud_sub_active:
            return
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, self.pointcloud_topic, self.cloud_callback, sensor_qos)
        self.cloud_sub_active = True
        self.localization_finished = False
        self.awaiting_verifier = False
        self.last_attempt_odom_t_lidar = None
        self.last_attempt_stamp = None
        self.attempt_count = 0
        self.waiting_motion_status_count = 0
        self.latest_tf_fallback_count = 0
        self.frames.clear()
        self.publish_status(
            "BEVPlace++ 已唤醒：检测到局部跟踪丢失，重新开始全局搜索。"
        )
        self.get_logger().info("BEVPlace++ woken up: re-subscribed to point cloud for global search")

    def load_model(self) -> None:
        try:
            import torch  # noqa: WPS433
        except ImportError as exc:
            raise RuntimeError("BEVPlace++ 需要 torch/torchvision，请先激活 workspace venv") from exc
        if not torch.cuda.is_available():
            raise RuntimeError("官方 REIN.py forward 使用 .cuda()，当前环境没有可用 CUDA")
        scripts_dir = Path(__file__).resolve().parent
        if str(scripts_dir) not in sys.path:
            sys.path.insert(0, str(scripts_dir))
        # 官方 REIN.py 会默认请求 torchvision 预训练 ResNet；在线定位只依赖后续 checkpoint 覆盖。
        import torchvision.models as tv_models  # noqa: WPS433

        original_resnet34 = tv_models.resnet34

        def resnet34_no_download(*args, **kwargs):
            kwargs["pretrained"] = False
            kwargs.pop("weights", None)
            return original_resnet34(*args, **kwargs)

        tv_models.resnet34 = resnet34_no_download
        from REIN import REIN  # noqa: WPS433

        self.torch = torch
        self.model = REIN().cuda().eval()
        checkpoint = load_trusted_checkpoint(torch, self.checkpoint, map_location="cuda")
        state_dict = checkpoint["state_dict"] if isinstance(checkpoint, dict) and "state_dict" in checkpoint else checkpoint
        self.model.load_state_dict(state_dict)

    def load_database(self) -> None:
        manifest_path = self.bev_database_dir / "manifest.csv"
        if not manifest_path.exists():
            raise RuntimeError(f"BEV manifest 不存在: {manifest_path}")
        if not self.descriptors_file.exists():
            raise RuntimeError(f"BEV descriptors 不存在: {self.descriptors_file}")
        data = np.load(self.descriptors_file)
        desc_key = "descriptors" if "descriptors" in data.files else data.files[0]
        descriptors = normalize_descriptors(data[desc_key])
        ids = data["ids"].astype(np.int32) if "ids" in data.files else None
        local_feats = data["local_feats"].astype(np.float32) if "local_feats" in data.files else None

        descriptor_by_id: Dict[int, np.ndarray] = {}
        local_feat_by_id: Dict[int, np.ndarray] = {}
        with manifest_path.open("r", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        if ids is None:
            if len(rows) != descriptors.shape[0]:
                raise RuntimeError("descriptor 行数和 manifest 行数不一致，且 npz 中没有 ids")
            for index, row in enumerate(rows):
                keyframe_id = int(row["id"])
                descriptor_by_id[keyframe_id] = descriptors[index]
                if local_feats is not None:
                    local_feat_by_id[keyframe_id] = local_feats[index]
        else:
            for index, keyframe_id in enumerate(ids):
                descriptor_by_id[int(keyframe_id)] = descriptors[index]
                if local_feats is not None:
                    local_feat_by_id[int(keyframe_id)] = local_feats[index]

        self.database.clear()
        for row in rows:
            keyframe_id = int(row["id"])
            descriptor = descriptor_by_id.get(keyframe_id)
            if descriptor is None:
                continue
            image_name = row["image_name"]
            image = cv2.imread(str(self.bev_database_dir / "bev_imgs" / image_name), cv2.IMREAD_GRAYSCALE)
            if image is None:
                self.get_logger().warn(f"跳过无法读取的 BEV 图像: {image_name}")
                continue
            rotation = quaternion_to_matrix(
                [
                    float(row["ros_qx"]),
                    float(row["ros_qy"]),
                    float(row["ros_qz"]),
                    float(row["ros_qw"]),
                ]
            )
            translation = np.array([float(row["ros_x"]), float(row["ros_y"]), float(row["ros_z"])], dtype=np.float64)
            self.database.append(
                DatabaseEntry(
                    keyframe_id,
                    image_name,
                    homogeneous(rotation, translation),
                    descriptor,
                    image,
                    local_feat_by_id.get(keyframe_id),
                )
            )
        if not self.database:
            raise RuntimeError("没有可用的 BEVPlace++ database entry")

    def cloud_callback(self, msg: PointCloud2) -> None:
        stamp = Time.from_msg(msg.header.stamp)
        frame_id = msg.header.frame_id or self.lidar_frame
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.odom_frame,
                frame_id,
                stamp,
                timeout=Duration(nanoseconds=50_000_000),
            )
        except TransformException as exc:
            if not self.use_latest_tf_on_extrapolation:
                self.publish_status(f"等待点云TF {self.odom_frame}->{frame_id}：{exc}")
                return
            try:
                # FAST-LIO 点云通常比 odom TF 快约数毫秒；回退到最新 TF，避免所有点云被丢弃。
                tf_msg = self.tf_buffer.lookup_transform(
                    self.odom_frame,
                    frame_id,
                    Time(),
                    timeout=Duration(nanoseconds=50_000_000),
                )
                self.latest_tf_fallback_count += 1
                if self.latest_tf_fallback_count == 1 or self.latest_tf_fallback_count % 100 == 0:
                    self.publish_status(
                        "点云时间略超前于 odom TF，已自动使用最新 TF；"
                        f"累计回退 {self.latest_tf_fallback_count} 帧。"
                    )
            except TransformException as latest_exc:
                self.publish_status(f"等待最新点云TF {self.odom_frame}->{frame_id}：{latest_exc}")
                return
        points_lidar = pointcloud2_xyz(msg)
        if points_lidar.shape[0] == 0:
            return
        odom_t_lidar = transform_from_tf(tf_msg)
        points_odom = transform_points(odom_t_lidar, points_lidar)
        self.frames.append(FrameRecord(stamp, odom_t_lidar, points_odom.astype(np.float32, copy=False)))
        while len(self.frames) > self.max_accumulated_frames:
            self.frames.popleft()

    def build_current_local_bev(self) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, Time]]:
        if len(self.frames) < self.min_accumulated_frames:
            self.publish_status(f"waiting_local_submap frames={len(self.frames)}")
            return None
        latest = self.frames[-1]
        cutoff = latest.stamp.nanoseconds - int(self.local_submap_duration_sec * 1e9)
        selected = [frame for frame in self.frames if frame.stamp.nanoseconds >= cutoff]
        if len(selected) < self.min_accumulated_frames:
            self.publish_status(f"waiting_local_submap recent_frames={len(selected)}")
            return None
        merged_odom = np.concatenate([frame.points_odom for frame in selected], axis=0)
        center = latest.odom_t_lidar[:3, 3].reshape(1, 3)
        radius_mask = np.linalg.norm(merged_odom[:, :2] - center[:, :2], axis=1) <= self.local_submap_radius_m
        merged_odom = merged_odom[radius_mask]
        latest_lidar_t_odom = np.linalg.inv(latest.odom_t_lidar)
        local_points = transform_points(latest_lidar_t_odom, merged_odom)
        local_points = voxel_downsample(local_points.astype(np.float32, copy=False), self.local_submap_voxel_leaf_size)
        bev_points = filter_bev_points(
            local_points,
            self.bev_variant,
            self.ceiling_z_m,
            self.ground_z_min_m,
            self.ground_z_max_m,
        )
        image = bev_image(bev_points, self.bev_range_m, self.bev_resolution_m)
        if np.count_nonzero(image) < 20:
            self.publish_status("reject sparse_current_bev")
            return None
        return image, local_points, latest.odom_t_lidar, latest.stamp

    def infer_features(self, image: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        batch = image.astype(np.float32)[None, None, :, :] / 256.0
        batch = np.repeat(batch, 3, axis=1)
        with self.torch.no_grad():
            tensor = self.torch.from_numpy(batch).cuda(non_blocking=True)
            _, local_feat, global_desc = self.model(tensor)
        desc = global_desc.detach().cpu().numpy().astype(np.float32)
        local = local_feat.detach().cpu().numpy()[0].astype(np.float32)
        return normalize_descriptors(desc)[0], local

    def ensure_entry_local_feat(self, entry: DatabaseEntry) -> np.ndarray:
        if entry.local_feat is None:
            _, entry.local_feat = self.infer_features(entry.image)
        return entry.local_feat

    def top_k(
        self,
        descriptor: np.ndarray,
        allowed_indices: Optional[np.ndarray] = None,
    ) -> List[Tuple[DatabaseEntry, float]]:
        db_desc = np.stack([entry.descriptor for entry in self.database], axis=0)
        distances = np.sum((db_desc - descriptor.reshape(1, -1)) ** 2, axis=1)
        if allowed_indices is not None:
            allowed = np.asarray(allowed_indices, dtype=np.int64)
            if allowed.size == 0:
                return []
            subset = distances[allowed]
            order = np.argsort(subset)[: self.top_k_candidates]
            return [(self.database[int(allowed[i])], float(subset[i])) for i in order]
        order = np.argsort(distances)[: self.top_k_candidates]
        return [(self.database[int(index)], float(distances[index])) for index in order]

    def nearby_keyframe_indices(self, center_map: np.ndarray, radius_m: float) -> np.ndarray:
        """返回与给定 map->lidar 位姿平移量距离 <= radius_m 的关键帧在数据库中的下标。"""
        positions = np.array([entry.map_t_lidar[:2, 3] for entry in self.database], dtype=np.float64)
        distances = np.linalg.norm(positions - center_map[:2, 3], axis=1)
        return np.where(distances <= radius_m)[0]

    def estimate_current_map_position(self, odom_t_lidar: np.ndarray) -> Optional[np.ndarray]:
        """用最新 map->odom TF 结合当前 odom->lidar 位姿估计当前 map 下位姿（平面近似）。"""
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.odom_frame,
                Time(),
                timeout=Duration(nanoseconds=50_000_000),
            )
        except TransformException:
            return None
        map_t_odom = transform_from_tf(tf_msg)
        return map_t_odom @ odom_t_lidar

    def select_retrieval(
        self, descriptor: np.ndarray, odom_t_lidar: np.ndarray
    ) -> Tuple[str, List[Tuple[DatabaseEntry, float]]]:
        """选择检索范围：定位成功后的重定位用里程计实时位姿限定附近关键帧，否则全局检索。"""
        if self.enable_odom_local_search and self.has_localized_once:
            map_t_lidar = self.estimate_current_map_position(odom_t_lidar)
            if map_t_lidar is not None:
                nearby = self.nearby_keyframe_indices(map_t_lidar, self.local_search_radius_m)
                if nearby.size > 0:
                    self.publish_status(
                        f"odom_local_search nearby={nearby.size} radius={self.local_search_radius_m:.1f}m"
                    )
                    return "local", self.top_k(descriptor, allowed_indices=nearby)
                self.publish_status(
                    f"odom_local_search empty nearby=0 radius={self.local_search_radius_m:.1f}m "
                    f"fallback_to_global={self.local_search_fallback_to_global}"
                )
                if not self.local_search_fallback_to_global:
                    return "local", []
            else:
                self.publish_status("odom_local_search map->odom 不可用，改用全局检索。")
        return "global", self.top_k(descriptor)

    def score_retrieval(
        self,
        query_image: np.ndarray,
        query_local_feat: np.ndarray,
        odom_t_lidar: np.ndarray,
        retrieval: Sequence[Tuple[DatabaseEntry, float]],
    ) -> Tuple[List[CandidateResult], int]:
        candidates: List[CandidateResult] = []
        fallback_count = 0
        for entry, distance in retrieval:
            if distance > self.max_descriptor_distance:
                continue
            db_t_query, inliers, ratio = self.estimate_bev_ransac(query_image, query_local_feat, entry)
            if db_t_query is None:
                self.publish_status(
                    f"reject_ransac id={entry.keyframe_id} desc={distance:.4f} inliers={inliers} ratio={ratio:.2f}"
                )
                if not self.enable_descriptor_gicp_fallback or fallback_count >= self.descriptor_gicp_fallback_top_k:
                    continue
                # 全局描述子只确定地点。先把数据库关键帧位姿作为位置初值，
                # 航向不确定性由 verifier 的多 yaw small_gicp 搜索处理。
                db_t_query = np.eye(4, dtype=np.float64)
                fallback_count += 1
                initial_source = "descriptor_keyframe"
            else:
                initial_source = "rein_ransac"
            map_t_lidar = entry.map_t_lidar @ db_t_query
            map_t_odom = map_t_lidar @ np.linalg.inv(odom_t_lidar)
            # 导航发布只保留平面 3DoF，z/roll/pitch 后续交给 GICP/NDT 验证再决定。
            planar_map_t_odom = planar_transform(float(map_t_odom[0, 3]), float(map_t_odom[1, 3]), yaw_from_transform(map_t_odom))
            candidates.append(
                CandidateResult(
                    entry,
                    distance,
                    inliers,
                    ratio,
                    db_t_query,
                    map_t_lidar,
                    planar_map_t_odom,
                    initial_source,
                )
            )
        return candidates, fallback_count

    def sample_local_descriptors(
        self,
        local_feat: np.ndarray,
        keypoints: Sequence[cv2.KeyPoint],
    ) -> Tuple[List[cv2.KeyPoint], Optional[np.ndarray]]:
        if local_feat.ndim != 3:
            return [], None
        _, height, width = local_feat.shape
        kept = []
        descriptors = []
        for keypoint in keypoints:
            col = int(keypoint.pt[0])
            row = int(keypoint.pt[1])
            if 0 <= row < height and 0 <= col < width:
                kept.append(keypoint)
                descriptors.append(local_feat[:, row, col])
        if not descriptors:
            return [], None
        return kept, np.stack(descriptors, axis=0).astype(np.float32, copy=False)

    def estimate_bev_ransac(
        self,
        query_image: np.ndarray,
        query_local_feat: np.ndarray,
        entry: DatabaseEntry,
    ) -> Tuple[Optional[np.ndarray], int, float]:
        fast = cv2.FastFeatureDetector_create(threshold=self.fast_threshold)
        query_keypoints = fast.detect(query_image, None)
        db_keypoints = fast.detect(entry.image, None)
        if len(query_keypoints) < 4 or len(db_keypoints) < 4:
            return None, 0, 0.0
        query_keypoints, query_desc = self.sample_local_descriptors(query_local_feat, query_keypoints)
        db_keypoints, db_desc = self.sample_local_descriptors(self.ensure_entry_local_feat(entry), db_keypoints)
        if query_desc is None or db_desc is None or len(query_keypoints) < 4 or len(db_keypoints) < 4:
            return None, 0, 0.0

        matcher = cv2.BFMatcher(cv2.NORM_L2)
        if len(db_desc) >= 2:
            knn_matches = matcher.knnMatch(query_desc, db_desc, k=2)
            matches = [item[0] for item in knn_matches if item]
        else:
            matches = matcher.match(query_desc, db_desc)
        matches = sorted(matches, key=lambda match: match.distance)
        if len(matches) < 4:
            return None, 0, 0.0
        keep = matches[: min(len(matches), self.max_local_feature_matches)]
        query_uv = np.array([query_keypoints[match.queryIdx].pt for match in keep], dtype=np.float32)
        db_uv = np.array([db_keypoints[match.trainIdx].pt for match in keep], dtype=np.float32)
        image_center = np.array([[query_image.shape[1] // 2, query_image.shape[0] // 2]], dtype=np.float32)
        query_metric = (image_center - query_uv) * self.bev_resolution_m
        db_metric = (image_center - db_uv) * self.bev_resolution_m
        try:
            rigid, mask, _ = rigidRansac(query_metric, db_metric)
        except Exception as exc:
            self.publish_status(f"reject_ransac_exception id={entry.keyframe_id} error={type(exc).__name__}")
            return None, 0, 0.0
        if rigid is None or not np.isfinite(rigid).all():
            return None, 0, 0.0
        mask = np.asarray(mask).reshape(-1).astype(bool)
        inliers = int(np.count_nonzero(mask))
        ratio = inliers / max(len(keep), 1)
        if inliers < self.min_ransac_inliers or ratio < self.min_ransac_inlier_ratio:
            return None, inliers, ratio
        yaw = math.atan2(float(rigid[1, 0]), float(rigid[0, 0]))
        db_t_query = planar_transform(float(rigid[0, 2]), float(rigid[1, 2]), yaw)
        return db_t_query, inliers, ratio

    def try_relocalize(self) -> None:
        if self.localization_finished or not self.cloud_sub_active:
            return
        built = self.build_current_local_bev()
        if built is None:
            return
        query_image, registration_points, odom_t_lidar, stamp = built

        if self.awaiting_verifier:
            wait_sec = (self.get_clock().now().nanoseconds - self.verifier_wait_started_ns) / 1e9
            if wait_sec < self.verifier_result_timeout_sec:
                return
            self.awaiting_verifier = False
            self.publish_status(
                f"auto_retry attempt={self.attempt_count} verifier_timeout={wait_sec:.1f}s wait_odom_motion"
            )

        moved, translation, yaw_deg = self.moved_since_last_attempt(odom_t_lidar)
        stationary_wait_sec = 0.0
        if self.last_attempt_stamp is not None:
            stationary_wait_sec = max(
                0.0, (stamp.nanoseconds - self.last_attempt_stamp.nanoseconds) / 1e9
            )
        stationary_retry_due = (
            self.last_attempt_stamp is not None
            and stationary_wait_sec >= self.stationary_retry_period_sec
        )
        if self.auto_retry_until_localized and not moved and not stationary_retry_due:
            self.waiting_motion_status_count += 1
            # 限制等待日志频率；点云仍持续更新，达到门槛时立即使用最新帧。
            if self.waiting_motion_status_count % 5 == 1:
                self.publish_status(
                    f"auto_retry waiting_odom_motion translation={translation:.3f}m "
                    f"yaw={yaw_deg:.2f}deg stationary_wait={stationary_wait_sec:.1f}s "
                    f"latest_stamp={stamp.nanoseconds}"
                )
            return

        self.waiting_motion_status_count = 0
        if stationary_retry_due and not moved:
            self.publish_status(
                f"auto_retry stationary_timeout={stationary_wait_sec:.1f}s "
                "use_latest_cloud_without_motion"
            )
        self.last_attempt_odom_t_lidar = odom_t_lidar.copy()
        self.last_attempt_stamp = stamp
        self.attempt_count += 1
        self.publish_status(
            f"auto_retry attempt={self.attempt_count} use_latest_cloud stamp={stamp.nanoseconds} "
            f"frames={len(self.frames)}"
        )
        descriptor, query_local_feat = self.infer_features(query_image)
        search_mode, retrieval = self.select_retrieval(descriptor, odom_t_lidar)
        candidates, fallback_count = self.score_retrieval(
            query_image, query_local_feat, odom_t_lidar, retrieval
        )
        if not candidates and search_mode == "local" and self.local_search_fallback_to_global:
            self.publish_status("odom_local_search 附近关键帧无通过候选，回退全局搜索重试。")
            candidates, fallback_count = self.score_retrieval(
                query_image, query_local_feat, odom_t_lidar, self.top_k(descriptor)
            )
        if not candidates:
            self.publish_status(
                f"BEVPlace++匹配失败：第 {self.attempt_count} 次没有满足距离门限的描述子候选，"
                "等待 odom 运动或静止重试周期后使用最新点云重试。"
            )
            return
        candidates.sort(key=lambda item: (-item.ransac_inliers, item.descriptor_distance))
        self.publish_source_cloud(registration_points, stamp)
        self.publish_candidates(candidates, stamp)
        self.awaiting_verifier = True
        self.verifier_wait_started_ns = self.get_clock().now().nanoseconds
        best = candidates[0]
        status = (
            "BEVPlace++已找到候选，正在等待 small_gicp 验证："
            f"id={best.entry.keyframe_id} desc={best.descriptor_distance:.4f} "
            f"initial={best.initial_source} fallback={fallback_count} "
            f"inliers={best.ransac_inliers} ratio={best.ransac_ratio:.2f} "
            f"map_odom_xyyaw={best.map_t_odom[0,3]:.3f},{best.map_t_odom[1,3]:.3f},{math.degrees(yaw_from_transform(best.map_t_odom)):.2f}"
        )
        if self.publish_map_to_odom and self.allow_unverified_publish:
            self.publish_map_to_odom_tf(best.map_t_odom)
            status += " published_unverified=true"
        elif self.publish_map_to_odom:
            status += " publish_blocked=small_gicp_verification_not_connected"
        self.publish_status(status)

    def publish_source_cloud(self, points: np.ndarray, stamp: Time) -> None:
        prepared = prepare_registration_points(
            points[:, :3].astype(np.float32, copy=False),
            self.verifier_source_voxel_leaf_size,
            self.verifier_source_enable_range_filter,
            self.verifier_source_min_range_m,
            self.verifier_source_max_range_m,
            self.verifier_source_enable_z_filter,
            self.verifier_source_min_z_m,
            self.verifier_source_max_z_m,
        )
        header = Header()
        header.frame_id = self.lidar_frame
        header.stamp = stamp.to_msg()
        msg = point_cloud2.create_cloud_xyz32(header, prepared.tolist())
        self.source_cloud_pub.publish(msg)
        self.publish_status(
            f"verifier_source_cloud raw_points={points.shape[0]} sent_points={prepared.shape[0]} "
            f"bytes={len(msg.data)} voxel={self.verifier_source_voxel_leaf_size:.2f}m qos=RELIABLE"
        )

    def publish_candidates(self, candidates: Sequence[CandidateResult], stamp: Time) -> None:
        selected = list(candidates[: self.top_k_candidates])
        # PoseArray 本身不携带关键帧 ID；用同一时间戳发布 ID 数组，供 verifier
        # 精确加载 manifest 中对应的 keyframes/*.pcd，避免按位置猜测关键帧。
        ids_msg = Int64MultiArray()
        ids_msg.data = [int(stamp.nanoseconds)] + [int(candidate.entry.keyframe_id) for candidate in selected]
        self.candidate_ids_pub.publish(ids_msg)

        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp.to_msg()
        msg.poses = [pose_msg_from_transform(candidate.map_t_lidar) for candidate in selected]
        self.candidates_pub.publish(msg)

    def publish_map_to_odom_tf(self, map_t_odom: np.ndarray) -> None:
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.odom_frame
        quat = matrix_to_quaternion_xyzw(map_t_odom[:3, :3])
        msg.transform.translation.x = float(map_t_odom[0, 3])
        msg.transform.translation.y = float(map_t_odom[1, 3])
        msg.transform.translation.z = float(map_t_odom[2, 3])
        msg.transform.rotation.x = float(quat[0])
        msg.transform.rotation.y = float(quat[1])
        msg.transform.rotation.z = float(quat[2])
        msg.transform.rotation.w = float(quat[3])
        self.tf_broadcaster.sendTransform(msg)

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(text)


def main() -> None:
    rclpy.init()
    try:
        node = BevplaceRelocalizationNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        import traceback
        from datetime import datetime
        crash_log = Path("/tmp/bevplace_relocalization_crash.log")
        with crash_log.open("a", encoding="utf-8") as handle:
            handle.write(f"\n===== {datetime.now().isoformat(timespec='seconds')} =====\n")
            traceback.print_exc(file=handle)
        raise
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
