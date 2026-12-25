#!/usr/bin/env python3
"""BEVPlace++ 实验版在线召回节点。

这个节点把 BEVPlace++ 接到“候选召回 + 粗位姿生成”这一层。
优先使用官方 local_feat RANSAC 初值；RANSAC 失败时仍可把全局描述子候选交给
C++ verifier，用对应关键帧点云和多 yaw small_gicp 完成最终位姿估计。
"""

from __future__ import annotations

import csv
import json
import math
import re
import sys
import threading
from collections import OrderedDict, deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Deque, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped, TransformStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, Int64, Int64MultiArray, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from RANSAC import rigidRansac


# 每次 BEVPlace 匹配尝试写一行的结构化日志列（见 _write_match_row / _finalize_match_row）。
MATCH_LOG_COLUMNS = [
    "run_id",
    "timestamp",
    "event",
    "attempt_seq",
    "attempt_number",
    "mode",
    "attempt_label",
    "frames",
    "frame_age_sec",
    "submap_span_sec",
    "submap_span_xy_m",
    "query_points",
    "query_bev_nonzero",
    "search_mode",
    "nearby_count",
    "retrieval_count",
    "radius_m",
    "center_x",
    "center_y",
    "fallback_used",
    "fallback_count",
    "ransac_pass_count",
    "node_elapsed_sec",
    "candidate_details",
    "best_candidate_id",
    "best_desc",
    "best_inliers",
    "best_ratio",
    "best_initial",
    "best_map_odom_x",
    "best_map_odom_y",
    "best_map_odom_yaw_deg",
    "anchor_before_x",
    "anchor_before_y",
    "anchor_before_yaw_deg",
    "verifier_result",
    "verdict_latency_sec",
    "verifier_rank",
    "verifier_candidate_id",
    "fitness",
    "overlap",
    "overlap_st",
    "overlap_ts",
    "yaw_corr",
    "z_fix",
    "runner_id",
    "runner_sep",
    "agg",
    "published",
    "verifier_map_odom_x",
    "verifier_map_odom_y",
    "verifier_map_odom_yaw_deg",
    "published_map_odom_x",
    "published_map_odom_y",
    "published_map_odom_yaw_deg",
    "correction_dx_m",
    "correction_dy_m",
    "correction_dyaw_deg",
    "yaw_only",
    "yaw_raw_delta_deg",
    "yaw_applied_delta_deg",
    "xy_withheld_m",
    "verdict_detail",
]


@dataclass
class FrameRecord:
    stamp: Time
    odom_t_lidar: np.ndarray
    points_odom: np.ndarray
    # 这一帧被本节点收到时的墙上时刻。stamp 用来看「子图时间窗」，arrival 用来看
    # 「点云内容到底有多旧」——节点自己被 torch 推理卡住几秒时，stamp 与 arrival 会分开。
    arrival_wall_sec: float = 0.0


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
        self.prior_mode = self.declare_parameter("prior_mode", "legacy").value
        if self.prior_mode not in ("legacy", "synced", "fixed"):
            raise ValueError("prior_mode must be legacy, synced or fixed")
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
                # 子图规模闸门（首次定位除外）：已经定位过之后，子图少于这么多帧就不发起
                # BEVPlace 尝试，继续等静止帧攒够。
                # 拐角停转的「停—转—停」里有一串 1s 级假静止，每次都清空子图，于是 attempt
                # 常拿 7~10 帧（1~2s）的碎子图去检索：实测 desc 0.23~0.40、RANSAC 内点比
                # 0.08~0.19（≈瞎猜），结果在 1m 量级乱跳，验证器必然判不一致；攒到 27~40 帧时
                # desc 0.08、内点比 0.45~0.51，结果彼此只差几厘米。取 15（≈静止 3~5s）。
                ("min_attempt_frames", 15),
                # 子图点云的「内容年龄」上限（墙钟秒，<=0 关闭）：
                # 本节点一次尝试要跑 torch 推理 + RANSAC，实测在繁忙的 Jetson 上会把
                # 回调队列压住好几秒（日志里 srccloud_age 到过 15s+）。积压期间子图里全是
                # 旧位置的点，用它配出来的位姿是「几秒前的位置」，再拿去做 map->odom 锚点
                # 就会按「速度 × 滞后」固化错误（实测 1.0~1.8m），停车后所有测量都与这个
                # 被污染的锚点对不上，门限全拒 → 看起来像定位死锁。
                # 所以：太老的帧不进子图，最新帧都过期就整次跳过快（宁可不定位，也别锚偏）。
                ("max_frame_age_sec", 3.0),
                ("enable_submap_age_guard", True),
                # 多线程执行器线程数（>=2）。见 main() 里的说明：TF 不能跟 torch 抢同一条线程。
                ("executor_threads", 3),
                ("relocalization_period_sec", 2.0),
                ("auto_retry_until_localized", True),
                ("retry_translation_m", 0.50),
                ("retry_yaw_deg", 10.0),
                ("stationary_retry_period_sec", 6.0),
                ("cloud_stall_timeout_sec", 3.0),
                ("verifier_result_timeout_sec", 30.0),
                ("use_latest_tf_on_extrapolation", True),
                # 点云按 stamp 查不到 odom TF 时先挂起等 FAST-LIO 追上，别立刻用「最新 TF」凑
                # （最新 TF 配的不是这一帧的时刻，会按「速度 × 错位时间」把 map->odom 配歪；
                # FAST-LIO 发布 odom 比点云晚约 0.3s，实测 27~30% 的帧会走这条路）。
                # 0 = 关闭等待（恢复旧行为：立刻回退/丢帧）。
                ("odom_tf_wait_sec", 0.5),
                ("bev_variant", "A_all"),
                ("bev_range_m", 40.0),
                ("bev_resolution_m", 0.4),
                ("ceiling_z_m", 1.8),
                ("ground_z_min_m", -0.45),
                ("ground_z_max_m", 0.10),
                ("top_k_candidates", 10),
                # 候选空间去重：新候选与已选候选的 map 平面位置相距小于该值就跳过，
                # 避免 top-K 全是同一地点相邻的重复关键帧（库关键帧间距约 0.2m）。
                # <=0 关闭（保持旧行为）。
                ("candidate_min_separation_m", 0.0),
                # verifier 每次实际做 GICP 的候选名额（需与 verifier 的
                # max_candidates_to_verify 保持一致）；从中按
                # nearest_keyframe_quota_ratio 留一半名额给空间上离搜索圆心最近的
                # 关键帧（按 candidate_min_separation_m 做位置去重），避免描述子排序
                # 把真正近邻挤掉。
                ("verifier_candidate_slots", 8),
                ("nearest_keyframe_quota_ratio", 0.5),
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
                # 数据库 npz 只存了 ids/descriptors（没有 local_feats）时，每个检索候选都要
                # 现场跑一次 CUDA 前向（实测 0.090s/次，且带一次 cuda.empty_cache）。这里保留
                # 最近 N 个关键帧的 local_feat 做有界缓存，见 ensure_entry_local_feat。
                ("local_feat_cache_size", 12),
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
                ("enable_motion_stop_submap_reset", True),
                # 2026-11-30 放宽（用户要求）：停靠点的车在停稳收尾时还会溜 4~5cm/s，
                # 原来的 0.05m/s+3 帧会把它判成"又动了"→ 到站纠偏被 abort_moving 掐掉
                # （11-30 15:46 轮停靠点 #4 就是 2s 溜 9cm 被掐）。行进中的真实起步是
                # ≥0.12m/s、原地转 ≥0.4rad/s，放宽到 0.10m/s / 0.08rad/s + 5 帧不会误判。
                ("motion_stop_linear_threshold", 0.10),
                ("motion_stop_angular_threshold", 0.08),
                ("motion_stop_confirm_frames", 5),
                # ---- 停靠点纠偏（2026-10-30）----
                # 路径跟踪到达临时停靠点停稳后，不做全局检索，只在「当前里程计推算的 map 位置
                # 周围 docking_correction_radius_m 内」检索关键帧并修正 map->odom。
                # 触发源是 waypoint_docking 的状态话题（到达时发一次「停靠中 #N」），命中关键词
                # 即启动一次「一次性」纠偏：唤醒 → 攒静止帧 → 局部检索 → verifier 验证 →
                # 采纳后重新休眠。超时/次数用完/车又动了都会收工，不会在停靠点空转烧 CPU。
                ("enable_docking_correction", True),
                ("docking_correction_status_topic", "/waypoint_docking/status"),
                ("docking_correction_trigger_keywords", ["停靠中"]),
                ("docking_correction_radius_m", 10.0),
                # 第 1 个样本被采纳后，后续样本的检索半径收到这个值（<=0 关闭）。
                # 第 1 次是「抽奖」，抽中以后后续只做「确认」：在刚采纳的位置附近再配一次，
                # 而不是把 10m 内 130 个关键帧重新赌一遍。这样两票吻合几乎必然发生，
                # 定稿快、也不会出现两票落在不同地点导致 agg_pending 空转到超时。
                ("docking_correction_refine_radius_m", 5.0),
                # 一次纠偏的总时限（墙钟秒）。
                # 4 候选时单次尝试约 11s、间隔 3s；两票吻合典型 25s，中途被拒一次约 40s，
                # 4 次全用完约 55s。停靠时长不够时会由「车又动了」提前收工。
                ("docking_correction_timeout_sec", 55.0),
                ("docking_correction_max_attempts", 4),
                # 两次尝试的最小间隔：verifier 一次 small_gicp 要 1~3s，密集重试只会排队。
                ("docking_correction_retry_period_sec", 4.0),
                # 局部检索为空时的兜底。默认 false：停靠纠偏必须是「就地小修」，
                # 一旦回退全局就可能跳到相似的另一条走廊/另一个簇。
                ("docking_correction_fallback_to_global", False),
                # 要求车确实停稳（相邻帧速度低于 motion_stop_* 阈值）才发起。
                ("docking_correction_require_stationary", True),
                # ---- 方案3：行进中周期纠偏（2026-11-07）----
                # 停车纠偏只在停靠点（几十米才一次）发生，直线段中间完全无人纠偏：
                # 实测每轮导航 FAST-LIO 的 map->odom 航向都被改 +2.0~2.4°，40m 直线
                # 就是 1.4m 横向偏差，而直线跟踪的基准是「车自己当前位姿」，控制器
                # 天生看不见这个整体旋转（见 path_follower 的 ip_line_x_）。
                # 这里补一个「每跑够 running_correction_distance_m 就用现有局部检索
                # + GICP + 跳变门再对一次」的安全网，动作和停靠纠偏完全一样，只是
                # 不要求停稳、只用局部检索、次数更少。默认开启，任何一项出问题都可以
                # 把 enable_running_correction 设 false 一键回到旧行为。
                ("enable_running_correction", True),
                # 触发条件：odom 位移达到这个距离（且距上次纠偏超过 min_interval）。
                # 取 12m 是和「每段直线 ~40m、漂移 ~0.05°/m」折中：太密会频繁唤醒
                # torch（Jetson 上每次尝试 ~2~5s CPU/GPU），太疏就起不到兜底作用。
                ("running_correction_distance_m", 12.0),
                ("running_correction_min_interval_sec", 20.0),
                # 局部检索半径。比停靠纠偏的 10m 还小：车在动，远处关键帧更容易
                # 撞上「同走廊长得像」的错误地点，宁可在估计值附近小范围修正。
                ("running_correction_radius_m", 8.0),
                # 本轮纠偏的第一个样本被采纳后，后续样本只在其附近确认（<=0 关闭）。
                ("running_correction_refine_radius_m", 4.0),
                ("running_correction_timeout_sec", 25.0),
                # 2 次：运动中 odom 每走 >0.5m，verifier 的中位聚合窗口就会被判成
                # 「新一次停留」而重置（consistency_reset_odom_dist_m），运动中必然
                # 攒不满共识。所以这里不指望多票定稿，第 1 票（已过 fitness/overlap/
                # 跳变门）就收工，第 2 票只是第 1 票被拒时的补测。
                ("running_correction_max_attempts", 2),
                # 运动中子图持续在刷新，不需要停稳等待；重试间隔取 2s（verifier 一次
                # small_gicp 1~3s，再密就只是排队）。
                ("running_correction_retry_period_sec", 2.0),
                # 绝不要求停稳：这个功能的意义就是在「车在走」的时候纠偏。
                ("running_correction_require_stationary", False),
                # 绝不回退全局：运动中一旦全局检索跳到别的走廊，map->odom 会当场被
                # 拉走最多 2.5m（跳变门上限），车正在走，这是最危险的失败模式。
                ("running_correction_fallback_to_global", False),
                # 「第 1 票就收工」：true 时 accept 即结束本轮（与停靠纠偏的「等中位
                # 窗口定稿」不同，原因见 running_correction_max_attempts 的注释）。
                ("running_correction_stop_on_accept", True),
                # 行进中纠偏的落地方式（三选一，改这一项即可来回切换）：
                #   full      = 现状，yaw 和平移一起应用。一票过门就落地，实测 2026-11-12
                #               run1 在 15:29:00/15:29:59 两次低重叠采纳把锚点平移了
                #               1.48m/1.88m（累计 3.4m），随后 6 次正确匹配因 3.5m >
                #               max_map_odom_jump_m 全被跳变门挡掉，偏差就这么留下了。
                #   yaw_only  = A 方案（推荐）。行进中只落地「旋转」，且绕机器人当前位置
                #               转（不改变车的 map 坐标）；平移一律不落地，等停靠点静止后
                #               的三票中位再修正。单次旋转上限见验证器的
                #               running_correction_max_yaw_deg。
                #   disabled  = B 方案，完全不发起行进中纠偏（等价 enable_running_correction
                #               设 false，但这里是一处开关，方便 A/B 来回切）。
                # 注意：yaw_only/disabled 只影响「行进中」这一路；停靠纠偏永远走 full。
                ("running_correction_mode", "yaw_only"),
                # 进程被拉起后的恢复（launch respawn / 手动重启）：启动时如果 map->odom 已经
                # 在发布（验证器的锚点还在、publish_localization_seed 关着时它会一直发），
                # 说明定位没丢，没必要再跑一次全局检索（慢，而且是错地点匹配的主要来源）。
                # 直接按「已定位」恢复：跳过全局重定位，立刻做一次局部检索 + 姿态修正，
                # 之后按 running_correction_distance_m 的周期继续。
                # 关掉（false）= 老行为：重启后一定先做全局检索。
                ("resume_from_existing_map_odom", True),
                # ---- RViz 手动给定位置 → 局部关键帧搜索（测试功能）----
                # RViz 的 2D Pose Estimate 发布 /initialpose（map->base_link）。开启后本节点
                # 不直接采纳该位姿，而是以它为圆心、在 manual_pose_search_radius_m 内的关键帧
                # 里做一次类停靠纠偏的 BEVPlace 检索 + verifier small_gicp 验证，通过后才由
                # verifier 按平滑曲线更新 map->odom。必须在 launch 里同时设
                # manual_pose_search_enable:=true，让 verifier 关闭「直接采纳 /initialpose」。
                ("enable_manual_pose_search", False),
                ("manual_pose_search_topic", "/initialpose"),
                ("manual_pose_search_radius_m", 8.0),
                ("manual_pose_search_refine_radius_m", 4.0),
                ("manual_pose_search_timeout_sec", 65.0),
                ("manual_pose_search_max_attempts", 5),
                ("manual_pose_search_retry_period_sec", 3.0),
                # 手动位姿是 base 系（RViz 给的是 map->base_link），换算到关键帧比较用的
                # map->lidar 圆心时用 odom->base_frame 与 odom->lidar 的 TF。
                ("base_frame", "base_link"),
                # ---- 每次匹配尝试写一行 CSV（默认开启）----
                # 文件在 <session_dir>/bevplace_match_logs/bevplace_match_<启动时间>.csv，
                # 或由 match_log_dir 指定（相对路径相对 session_dir）。
                ("enable_match_log", True),
                ("match_log_dir", ""),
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
        self.min_attempt_frames = int(self.get_parameter("min_attempt_frames").value)
        self.max_accumulated_frames = int(self.get_parameter("max_accumulated_frames").value)
        self.max_frame_age_sec = float(self.get_parameter("max_frame_age_sec").value)
        self.enable_submap_age_guard = bool(
            self.get_parameter("enable_submap_age_guard").value
        )
        if self.enable_submap_age_guard and self.max_frame_age_sec <= 0.0:
            raise ValueError("enable_submap_age_guard=true 时 max_frame_age_sec 必须大于 0")
        self.auto_retry_until_localized = bool(self.get_parameter("auto_retry_until_localized").value)
        self.retry_translation_m = float(self.get_parameter("retry_translation_m").value)
        self.retry_yaw_deg = float(self.get_parameter("retry_yaw_deg").value)
        self.stationary_retry_period_sec = float(
            self.get_parameter("stationary_retry_period_sec").value
        )
        self.verifier_result_timeout_sec = float(self.get_parameter("verifier_result_timeout_sec").value)
        self.cloud_stall_timeout_sec = float(self.get_parameter("cloud_stall_timeout_sec").value)
        if self.stationary_retry_period_sec <= 0.0:
            raise ValueError("stationary_retry_period_sec 必须大于 0")
        if self.cloud_stall_timeout_sec <= 0.0:
            raise ValueError("cloud_stall_timeout_sec 必须大于 0")
        self.use_latest_tf_on_extrapolation = bool(
            self.get_parameter("use_latest_tf_on_extrapolation").value
        )
        self.odom_tf_wait_sec = float(self.get_parameter("odom_tf_wait_sec").value)
        if self.odom_tf_wait_sec < 0.0:
            raise ValueError("odom_tf_wait_sec 不能小于 0")
        self.bev_variant = str(self.get_parameter("bev_variant").value)
        self.bev_range_m = float(self.get_parameter("bev_range_m").value)
        self.bev_resolution_m = float(self.get_parameter("bev_resolution_m").value)
        self.ceiling_z_m = float(self.get_parameter("ceiling_z_m").value)
        self.ground_z_min_m = float(self.get_parameter("ground_z_min_m").value)
        self.ground_z_max_m = float(self.get_parameter("ground_z_max_m").value)
        self.top_k_candidates = int(self.get_parameter("top_k_candidates").value)
        self.candidate_min_separation_m = float(
            self.get_parameter("candidate_min_separation_m").value
        )
        if self.candidate_min_separation_m < 0.0:
            raise ValueError("candidate_min_separation_m 不能小于 0")
        self.verifier_candidate_slots = max(
            1, int(self.get_parameter("verifier_candidate_slots").value)
        )
        self.nearest_keyframe_quota_ratio = float(
            self.get_parameter("nearest_keyframe_quota_ratio").value
        )
        if not 0.0 <= self.nearest_keyframe_quota_ratio <= 1.0:
            raise ValueError("nearest_keyframe_quota_ratio 必须在 [0, 1] 内")
        # local_feat 有界缓存（见 ensure_entry_local_feat）。hit/miss 计数用于验证加速是否真生效。
        self.local_feat_cache_size = max(0, int(self.get_parameter("local_feat_cache_size").value))
        self.local_feat_cache: "OrderedDict[int, np.ndarray]" = OrderedDict()
        self.local_feat_cache_lock = threading.Lock()
        self.local_feat_cache_hits = 0
        self.local_feat_cache_misses = 0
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
        self.enable_motion_stop_submap_reset = bool(
            self.get_parameter("enable_motion_stop_submap_reset").value
        )
        self.motion_stop_linear_threshold = float(
            self.get_parameter("motion_stop_linear_threshold").value
        )
        self.motion_stop_angular_threshold = float(
            self.get_parameter("motion_stop_angular_threshold").value
        )
        self.motion_stop_confirm_frames = int(
            self.get_parameter("motion_stop_confirm_frames").value
        )
        # Keep ros2 param get consistent with the running policy.
        if self.prior_mode == "fixed":
            self.set_parameters([
                Parameter("enable_docking_correction", value=False),
                Parameter("enable_running_correction", value=False),
            ])
        # ---- 停靠点纠偏 ----
        self.enable_docking_correction = bool(
            self.get_parameter("enable_docking_correction").value
        )
        self.docking_correction_status_topic = str(
            self.get_parameter("docking_correction_status_topic").value
        )
        self.docking_correction_trigger_keywords = [
            str(kw) for kw in self.get_parameter("docking_correction_trigger_keywords").value
        ]
        self.docking_correction_radius_m = float(
            self.get_parameter("docking_correction_radius_m").value
        )
        self.docking_correction_refine_radius_m = float(
            self.get_parameter("docking_correction_refine_radius_m").value
        )
        self.docking_correction_timeout_sec = float(
            self.get_parameter("docking_correction_timeout_sec").value
        )
        self.docking_correction_max_attempts = int(
            self.get_parameter("docking_correction_max_attempts").value
        )
        self.docking_correction_retry_period_sec = float(
            self.get_parameter("docking_correction_retry_period_sec").value
        )
        self.docking_correction_fallback_to_global = bool(
            self.get_parameter("docking_correction_fallback_to_global").value
        )
        self.docking_correction_require_stationary = bool(
            self.get_parameter("docking_correction_require_stationary").value
        )
        if self.docking_correction_timeout_sec <= 0.0:
            raise ValueError("docking_correction_timeout_sec 必须大于 0")
        if self.docking_correction_radius_m <= 0.0:
            raise ValueError("docking_correction_radius_m 必须大于 0")

        # ---- 方案3：行进中周期纠偏 ----
        self.enable_running_correction = bool(
            self.get_parameter("enable_running_correction").value
        )
        self.running_correction_distance_m = float(
            self.get_parameter("running_correction_distance_m").value
        )
        self.running_correction_min_interval_sec = float(
            self.get_parameter("running_correction_min_interval_sec").value
        )
        self.running_correction_radius_m = float(
            self.get_parameter("running_correction_radius_m").value
        )
        self.running_correction_refine_radius_m = float(
            self.get_parameter("running_correction_refine_radius_m").value
        )
        self.running_correction_timeout_sec = float(
            self.get_parameter("running_correction_timeout_sec").value
        )
        self.running_correction_max_attempts = int(
            self.get_parameter("running_correction_max_attempts").value
        )
        self.running_correction_retry_period_sec = float(
            self.get_parameter("running_correction_retry_period_sec").value
        )
        self.running_correction_require_stationary = bool(
            self.get_parameter("running_correction_require_stationary").value
        )
        self.running_correction_fallback_to_global = bool(
            self.get_parameter("running_correction_fallback_to_global").value
        )
        self.running_correction_stop_on_accept = bool(
            self.get_parameter("running_correction_stop_on_accept").value
        )
        self.running_correction_mode = str(
            self.get_parameter("running_correction_mode").value
        ).strip().lower()
        if self.running_correction_mode not in ("full", "yaw_only", "disabled"):
            raise ValueError(
                "running_correction_mode 只能是 full / yaw_only / disabled，"
                f"收到 {self.running_correction_mode!r}"
            )
        if self.running_correction_distance_m <= 0.0:
            raise ValueError("running_correction_distance_m 必须大于 0")
        if self.running_correction_radius_m <= 0.0:
            raise ValueError("running_correction_radius_m 必须大于 0")
        self.resume_from_existing_map_odom = bool(
            self.get_parameter("resume_from_existing_map_odom").value
        )
        if self.running_correction_timeout_sec <= 0.0:
            raise ValueError("running_correction_timeout_sec 必须大于 0")

        # ---- RViz 手动给定位置 → 局部关键帧搜索（测试功能）----
        self.enable_manual_pose_search = bool(
            self.get_parameter("enable_manual_pose_search").value
        )
        self.manual_pose_search_topic = str(
            self.get_parameter("manual_pose_search_topic").value
        )
        self.manual_pose_search_radius_m = float(
            self.get_parameter("manual_pose_search_radius_m").value
        )
        self.manual_pose_search_refine_radius_m = float(
            self.get_parameter("manual_pose_search_refine_radius_m").value
        )
        self.manual_pose_search_timeout_sec = float(
            self.get_parameter("manual_pose_search_timeout_sec").value
        )
        self.manual_pose_search_max_attempts = int(
            self.get_parameter("manual_pose_search_max_attempts").value
        )
        self.manual_pose_search_retry_period_sec = float(
            self.get_parameter("manual_pose_search_retry_period_sec").value
        )
        self.base_frame = str(self.get_parameter("base_frame").value)
        if self.manual_pose_search_radius_m <= 0.0:
            raise ValueError("manual_pose_search_radius_m 必须大于 0")
        if self.manual_pose_search_timeout_sec <= 0.0:
            raise ValueError("manual_pose_search_timeout_sec 必须大于 0")

        # ---- 每条匹配尝试的 CSV 日志 ----
        self.enable_match_log = bool(self.get_parameter("enable_match_log").value)
        self.match_log_dir = str(self.get_parameter("match_log_dir").value).strip()
        self.match_log_lock = threading.RLock()
        self._pending_match_rows: Dict[int, Dict[str, object]] = {}
        # 已经落盘的尝试行（保留最近若干条）：verifier 回执可能晚于节点
        # verifier_timeout / correction_end 的超时收工到达，此时补写一行 event=late_verdict，
        # 否则「实际已发布 map->odom 的迟到 accept」在 CSV 里会只看到 timeout。
        self._resolved_match_rows: Dict[int, Dict[str, object]] = {}
        self.match_log_run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.match_log_path: Optional[Path] = None
        self.match_log_file = None
        self.match_log_writer = None
        if self.enable_match_log:
            log_dir = (
                self.resolve_path(self.match_log_dir)
                if self.match_log_dir
                else self.session_dir / "bevplace_match_logs"
            )
            try:
                log_dir.mkdir(parents=True, exist_ok=True)
                self.match_log_path = log_dir / (
                    f"bevplace_match_{self.match_log_run_id}.csv"
                )
                self.match_log_file = self.match_log_path.open(
                    "w", newline="", encoding="utf-8"
                )
                self.match_log_writer = csv.DictWriter(
                    self.match_log_file, fieldnames=MATCH_LOG_COLUMNS
                )
                self.match_log_writer.writeheader()
                self.match_log_file.flush()
                self.get_logger().info(f"BEVPlace match log: {self.match_log_path}")
            except Exception as exc:
                self.enable_match_log = False
                self.match_log_path = None
                self.match_log_file = None
                self.match_log_writer = None
                self.get_logger().warn(
                    f"BEVPlace match log open failed ({type(exc).__name__}: {exc})，"
                    "继续运行但不写匹配 CSV"
                )

        self.frames: Deque[FrameRecord] = deque()
        # 点云回调与「尝试」回调现在跑在不同线程上（见下方 cloud_cb_group）：一次尝试要
        # 跑 torch + 等 verifier，耗时十几秒，期间必须让点云继续进队，否则子图内容在
        # 判定结束时已经过期。frames 是两边唯一共享的可变状态，用一把可重入锁保护。
        self._frames_lock = threading.RLock()
        self.database: List[DatabaseEntry] = []
        self.model = None
        self.torch = None
        self.localization_finished = False
        self.has_localized_once = False
        self.cloud_sub_active = True
        self.awaiting_verifier = False
        # 回执「对号入座」：每次提交尝试拿一个**全局递增**的序号（跨唤醒、跨纠偏轮次都不
        # 重复），随候选元数据发给验证器，验证器把它原样回显在 accept/reject 里。
        # 用途：验证器出结论要 4~7s，本节点 5s 就超时发下一次尝试了，于是上一次尝试的回执
        # 经常在「已经在等下一次」之后才到。旧实现会把那条回执当成当前尝试的结论——
        # 2026-11-12 run2 就是这么把第 1 次尝试的 accept 记成 attempts=2/2 的。
        self.verdict_seq = 0
        self.awaiting_verdict_seq = 0
        # 每个 attempt 序号对应的模式：running / docking / auto_retry。
        # 停靠纠偏只认自己发起的 full attempt，running 的迟到回执不能算到它头上。
        self._attempt_modes = {}
        self.late_verdict_count = 0
        self.last_attempt_odom_t_lidar: Optional[np.ndarray] = None
        self.last_attempt_stamp: Optional[Time] = None
        # 「静止重试」的墙上时钟基准。点云时间戳不可靠（RSAIRY 原始 stamp 走得比真实时间慢，
        # 且会随驱动状态停滞），单靠点云时间差会在点云断流时永远停在 0，导致重试静默失效。
        self.last_attempt_wall_sec: Optional[float] = None
        # 点云断流看门狗：最后一次收到有效点云的墙上时刻 + 告警去抖计数。
        self.last_frame_wall_sec = self.wall_now_sec()
        self.cloud_stall_status_count = 0
        # 是否已经收到过第一帧点云。本节点比雷达驱动先起（驱动开 socket 要 8~10s），
        # 不区分的话启动时必然先报一条断流 ERROR「无法继续全局重定位」，纯属误导。
        self.cloud_received_once = False
        self.verifier_wait_started_ns = 0
        self.attempt_count = 0
        self.waiting_motion_status_count = 0
        self.latest_tf_fallback_count = 0
        # 按 stamp 精确查到 odom TF 的帧数：与 latest_tf_fallback_count 一起用来说明
        # 「BEVPlace 拿到的 odom 到底是不是这一帧对应的那个时刻的」。
        self.exact_tf_lookup_count = 0
        # 按 stamp 查不到时先挂起等待的帧（等 odom TF 追上再入子图），以及丢弃计数。
        self.pending_odom_frames: List[List[object]] = []   # [[deadline_wall_sec, msg], ...]
        self._pending_odom_lock = threading.Lock()
        self.odom_tf_deferred_count = 0
        self.odom_tf_dropped_count = 0
        self.stale_submap_status_count = 0

        # ---- 停靠点纠偏状态 ----
        # correction_active：正在做「停靠就地纠偏」。它把 behave 从「找不找得到」变成
        # 「一次性任务」：不受「必须移动过 odom」门限、只走局部检索、到点收工。
        self.correction_active = False
        # 当前纠偏属于哪一种："" / "docking"（停靠点，要求停稳、多票定稿）/
        # "running"（方案3 行进中，不要求停稳、第 1 票收工）。同样置位 correction_active，
        # 这样 try_relocalize / verifier_status_callback 里所有既有判断都不用改。
        self.correction_mode = ""
        self.correction_attempts = 0
        # 本次纠偏期间是否真的停稳过。用来区分「刚到站还在溜车」和「停够了又开走」：
        # 只有停稳过之后检测到运动才提前收工，避免到站那一刻的一点溜车就把纠偏掐掉。
        self.correction_saw_stop = False
        self.correction_deadline_wall_sec = 0.0
        self.correction_count = 0
        self.correction_result = ""
        # 本次纠偏是否已经有过被 verifier 采纳的样本。有的话后续检索半径收到
        # docking_correction_refine_radius_m：后期样本只做「确认」，不再重新赌一个地点。
        self.correction_has_accept = False
        # manual 纠偏的检索圆心（map->lidar）：由 RViz /initialpose 换算而来。冷启动时
        # 还没有 map->odom，估计不出当前 map 位姿，所以这个圆心只在这里保存。
        self.manual_search_center_map_t_lidar: Optional[np.ndarray] = None

        # ---- 方案3（行进中周期纠偏）状态 ----
        self.running_correction_count = 0
        # 上次一轮 running 纠偏收工的墙上时刻：用 min_interval 防止「刚结束又立刻触发」。
        self.running_last_end_wall_sec = 0.0
        # odom 平面里程累计：只看 odom->lidar 自己的位移（不掺 map->odom），
        # 因为触发条件要的是「车觉得自己跑了多远」，和定位对错无关。
        self._running_odom_xy: Optional[np.ndarray] = None
        self._running_distance_since_correction = 0.0

        # 运动/静止检测状态：用于「移动→停止」时清空被糊点云污染的子图。
        self._prev_frame_odom_t_lidar: Optional[np.ndarray] = None
        self._prev_frame_stamp: Optional[Time] = None
        self._is_stopped = True
        self._consecutive_static_frames = 0
        self._consecutive_moving_frames = 0
        self._skip_moving_log_count = 0
        self._waiting_frames_status_count = 0

        # 缓存放宽到 60s：本节点一次尝试会占用执行器线程十几秒，点云回调可能被推迟到这个
        # 量级才轮到（此时才去按 stamp 查 odom）。10s 默认值会让这类查询查不到、退化成
        # 「最新 TF」，把「点云内容」和「odom 时刻」错开。verifier 那边同理（见 C++ 的
        # kTfCacheTimeSec），两边必须都能覆盖「一次判定的耗时」。
        self.tf_buffer = Buffer(cache_time=Duration(seconds=60))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        # 点云回调放进独立互斥组：节点其余回调（下面的 timer 等）默认共用一个互斥组，
        # 一次尝试在里面跑满十几秒，点云回调会被一起卡住 —— 表现为「判定时子图是新鲜的，
        # 判定结束时源点云已经过去十几秒」，verifier 那边按 stamp 查 odom 必然查不到
        # （tf2 缓存默认只有 10s），退回最新 TF 后按 v×Δt 假跳变拒绝正确候选（实测 1.79m/3.2°）。
        # 分成两个互斥组后，点云在另一次线程上继续进队。
        self.cloud_cb_group = MutuallyExclusiveCallbackGroup()
        self.cloud_sub = self.create_subscription(
            PointCloud2, self.pointcloud_topic, self.cloud_callback, sensor_qos,
            callback_group=self.cloud_cb_group)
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
        # 停靠纠偏的触发订阅。单独一个回调组：本节点一次尝试（torch + RANSAC + 等
        # verifier）能占住默认互斥组十几秒，和 timer 同组的话「到站」这条边沿信号要排队到
        # 下一次尝试结束才被处理，纠偏就白等一轮。休眠时这个订阅也必须活着（只休眠点云订阅）。
        self.prior_cancel_pub = None
        if self.prior_mode != "legacy":
            self.prior_cancel_pub = self.create_publisher(Int64, "/fastlio_nav2/prior_cancel", 10)
        self.get_logger().info(
            f"prior_mode={self.prior_mode} running={self.enable_running_correction} "
            f"docking={self.enable_docking_correction}")
        self.trigger_cb_group = MutuallyExclusiveCallbackGroup()
        self.docking_correction_sub = None
        if self.enable_docking_correction or self.prior_mode == "fixed":
            self.docking_correction_sub = self.create_subscription(
                String,
                self.docking_correction_status_topic,
                self.docking_correction_callback,
                10,
                callback_group=self.trigger_cb_group,
            )
        self.manual_pose_search_sub = None
        if self.enable_manual_pose_search:
            self.manual_pose_search_sub = self.create_subscription(
                PoseWithCovarianceStamped,
                self.manual_pose_search_topic,
                self.manual_pose_search_callback,
                10,
                callback_group=self.trigger_cb_group,
            )
        self.timer = self.create_timer(float(self.get_parameter("relocalization_period_sec").value), self.try_relocalize)
        # 方案3 的触发定时器：0.5s 轮询 odom->lidar 累计里程。
        # 放进 trigger_cb_group（和停靠触发订阅同组、与 try_relocalize 不同组）：
        # try_relocalize 一次能占住默认组十几秒，放同组会被饿死。
        self.running_correction_timer = self.create_timer(
            0.5, self._running_correction_tick, callback_group=self.trigger_cb_group
        )
        # 挂起的点云帧重试定时器：50ms 一拍，把「等 odom TF 追上」的帧补进来。
        # 放 cloud 组（这里的回调都很短），避免被 try_relocalize 的长任务饿死。
        self.pending_odom_timer = self.create_timer(
            0.05, self._retry_pending_odom_frames, callback_group=self.cloud_cb_group
        )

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
        # 回执对号入座（见 publish_candidates 里的负数哨兵）。verdict_seq 为 None = 老验证器
        # 不带这个字段，此时完全退回老行为，不做任何过滤。
        verdict_seq = self._verdict_attempt_seq(text)
        self._record_verifier_verdict(verdict_seq, text)
        if (
            verdict_seq is not None
            and verdict_seq != self.awaiting_verdict_seq
            and "bevplace_verifier accept" not in text
        ):
            # 迟到的**非采纳**回执：属于我们已经超时放弃的那一次尝试。绝不能拿它当当前这次
            # 尝试的结论 —— 旧实现会在这里清掉 awaiting_verifier，把「匹配失败」记到当前
            # 尝试头上，下一次重试的时机和日志因此都是错的（run2 日志里那种错位就源于此）。
            self.late_verdict_count += 1
            self.publish_status(
                f"ignored_late_verdict seq={verdict_seq} "
                f"awaiting={self.awaiting_verdict_seq} 已丢弃（属于上一次尝试的回执）"
                f" late_count={self.late_verdict_count} 详情=[{text}]"
            )
            return
        attempt_mode = (
            self._attempt_modes.get(verdict_seq) if verdict_seq is not None else None)
        # accept 必须区分归属：verifier 已经把结果写进 map->odom，但停靠纠偏只认
        # 自己发起的 full attempt。running 的迟到 accept / 旧序号 accept 不能算到当前
        # 纠偏头上，否则会出现「yaw-only 被当成停靠成功」或「abort 后的迟到 accept 收工」。
        seq_note = "" if verdict_seq is None else f" from_attempt={verdict_seq}"
        if "bevplace_verifier accept" in text:
            foreign = (
                verdict_seq is not None
                and self.correction_active
                and (
                    verdict_seq != self.awaiting_verdict_seq
                    or (attempt_mode is not None and attempt_mode != self.correction_mode)
                )
            )
            if foreign:
                self.late_verdict_count += 1
                self.publish_status(
                    f"ignored_foreign_accept seq={verdict_seq} mode={attempt_mode} "
                    f"current={self.correction_mode} awaiting={self.awaiting_verdict_seq}："
                    "不计入当前纠偏（verifier 已改 map->odom，但本次纠偏继续走自己的 full 尝试）"
                )
                return
            self.awaiting_verifier = False
            if self.correction_active:
                # 第一个样本过门后，后续样本改成「在它附近确认」(半径收紧)，见 select_retrieval。
                self.correction_has_accept = True
                # 中位数聚合窗口还没攒满：这次 accept 只是把一个样本记进了窗口，
                # 发布值还会随后续样本变化。继续采样，直到 verifier 回 agg_finalized，
                # 保证同一停靠点的最终修正值与「这次凑巧成功了几次」无关。
                # 行进中纠偏（方案3）例外：车在走，odom 每 0.5m 就会让 verifier 的
                # 聚合窗口按「新一次停留」重置（consistency_reset_odom_dist_m），
                # 运动中永远攒不满共识，等定稿只会空转到超时。所以它第 1 票即收工。
                stop_on_accept = self._corr_is_running() and self.running_correction_stop_on_accept
                pending = "" if stop_on_accept else self._median_window_pending(text)
                if pending:
                    self.publish_status(
                        f"{self._corr_label()} sampling {pending}：verifier 已采纳本次结果，"
                        f"但中位数窗口未满，继续采下一次（停靠内取中位后才算收工）。"
                        f"详情=[{text}]"
                    )
                    return
            if self.correction_active:
                # 纠偏成功收工。不让 _end_correction 处理：它会把
                # localization_finished 置真并休眠，而这里下面的分支还要区分
                # require_local_tracking_accept，各走各的收尾更清楚。
                label = self._corr_label()
                max_attempts = self._corr_max_attempts()
                if self._corr_is_running():
                    self.running_last_end_wall_sec = self.wall_now_sec()
                self.correction_active = False
                self.correction_mode = ""
                self.correction_result = "accepted"
                self.publish_status(
                    f"{label} accept attempts={self.correction_attempts}"
                    f"/{max_attempts}{seq_note}：verifier 已采纳，"
                    "map->odom 按平滑曲线修正（不会硬跳）"
                )
                self.get_logger().info(
                    f"correction ({label}) #{self.correction_count} accepted after "
                    f"{self.correction_attempts} attempt(s){seq_note}"
                )
            if self.require_local_tracking_accept and "manual_initialpose" not in text:
                # 首次 accept 即视作已定位：后续重定位走 15m odom-local 圈（带全局兜底），
                # 不再每次全地图全局搜索（省 CPU + 避免搜到远处的错误关键帧）。
                self.has_localized_once = True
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
            return
        # 一致性门的两种回执也是「终态回执」，不是丢包：
        #   consistency_pending  = 这轮候选 small_gicp 验证通过，但一致样本还没攒够
        #   consistency_reject   = 攒够了但三次结果散布超限
        # 旧实现只认 accept/reject 两个字符串，这两种都对不上 → awaiting_verifier 一直挂着，
        # 白等满 verifier_result_timeout_sec 才发下一轮。一致性要 3 个样本，于是每次修正被拖到
        # 60~90s（实测 verifier 2.8s 就回了 pending，之后 28s 纯等待）。
        if self.awaiting_verifier and (
            "bevplace_verifier consistency_pending" in text
            or "bevplace_verifier consistency_reject" in text
        ):
            self.awaiting_verifier = False
            reason = "一致性样本不足待积累" if "consistency_pending" in text else "连续结果不一致"
            self.publish_status(
                f"BEVPlace++第 {self.attempt_count} 次候选已通过 small_gicp（{reason}），"
                f"立即进入下一轮采样。详情=[{text}]"
            )
            return

    # verifier 的 accept 文本里带 agg=N/K（只在中位数聚合开启时出现）。
    _AGG_PROGRESS_RE = re.compile(r"agg=(\d+)/(\d+)")
    # candidate_ids 里「本次尝试只准落地旋转」的哨兵（见 running_correction_mode）。
    # 取值 -1_000_000_00X 远离 -(attempt_seq+1) 的量级，验证器按量级区分两者；
    # 老验证器只跳过负数（和跳过序号哨兵一样），所以新旧混跑都不受影响。
    _YAW_ONLY_SENTINEL = -1_000_000_001
    # 回执里带 attempt_seq=N（新验证器才有；老验证器不带 → 返回 None，退回老行为）。
    _VERDICT_SEQ_RE = re.compile(r"attempt_seq=(\d+)")

    def _verdict_attempt_seq(self, text: str) -> Optional[int]:
        match = self._VERDICT_SEQ_RE.search(text)
        return int(match.group(1)) if match else None

    def _median_window_pending(self, text: str) -> str:
        """中位数窗口是否还没「定稿」；返回 'agg=N/K' 表示还要继续采样，'' 表示已定稿/不适用。

        以 verifier 的 agg_finalized 为准，而不是「攒满 K 个」：窗口满了但样本互相
        分不开（agg_pending）时，verifier 还会继续滑动窗口等一致的样本，发布值仍可能变，
        此时收工等于把不确定性留在结果里。聚合/一致性定稿关掉时文本里没有 agg=，
        此处自动退回「首次 accept 即收工」的老行为。
        """
        match = self._AGG_PROGRESS_RE.search(text)
        if match is None:
            return ""
        filled, window = int(match.group(1)), int(match.group(2))
        if window <= 1 or "agg_finalized" in text:
            return ""
        return f"agg={filled}/{window}"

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

    # ======================== 停靠点纠偏 ========================
    def docking_correction_callback(self, msg: String) -> None:
        """waypoint_docking 到站时发一次「停靠中 #N」，命中关键词就启动一次就地纠偏。"""
        text = msg.data
        for keyword in self.docking_correction_trigger_keywords:
            if keyword and keyword in text:
                if self.prior_mode == "fixed":
                    # Complete the separate waypoint_docking process's wait immediately.
                    self.publish_status("docking_correction skip prior_mode=fixed")
                    return
                self.start_docking_correction(text, keyword)
                return

    def start_docking_correction(self, text: str, keyword: str) -> None:
        """停靠到站 → 只在当前 odom 推算位置周围 radius 内做一次局部定位修正。

        为什么不用常驻重定位：已经定位过之后本节点会休眠（省 CPU），而停靠点恰恰是
        最值得再校一次的时机（长时间跟踪后 map->odom 会积累几厘米到几十厘米的漂移，
        下一段路径就带着这个偏差走）。所以这里做的是「一次性任务」而不是常驻。
        """
        if self.correction_active and self._corr_is_running():
            # 行进中纠偏（方案3）正巧赶上车到站：立刻让位给停靠纠偏。
            # 停靠纠偏要求停稳、半径更大、可多票定稿，是更强的校正，不能因为
            # 一个后台任务正在跑就把它跳掉（否则停靠点这一枪白白流失）。
            self._end_correction("preempted_by_docking")
        if self.correction_active:
            # 同一次停靠里状态话题重发、或两个停靠点挨得很近：保持第一轮的计时，不重开。
            self.publish_status(
                f"docking_correction already_running keyword={keyword} "
                f"attempts={self.correction_attempts}/{self.docking_correction_max_attempts}"
            )
            return
        if not self.has_localized_once:
            # 没有过成功定位就没有可信的 map->odom，局部检索的圆心不存在；
            # 这种情况属于冷启动，交给常驻的全局检索，别在这里凑。
            self.publish_status(
                f"docking_correction skip keyword={keyword}：尚未定位成功过，局部纠偏没有圆心。"
            )
            return
        self.correction_active = True
        self.correction_mode = "docking"
        self.correction_attempts = 0
        self.correction_saw_stop = False
        self.correction_result = ""
        self.correction_has_accept = False
        self.correction_count += 1
        self.correction_deadline_wall_sec = self.wall_now_sec() + self.docking_correction_timeout_sec
        # 清掉上一轮尝试的基准：停车点本来就「没移动过」，不清的话
        # moved_since_last_attempt 会一直判「没动」，纠偏永远发不出去。
        self.last_attempt_odom_t_lidar = None
        self.last_attempt_stamp = None
        self.last_attempt_wall_sec = None
        self.waiting_motion_status_count = 0
        self.awaiting_verifier = False
        # 作废在飞的行进中 attempt：它的回执（attempt_seq 可能是 running 的旧序号）
        # 不能被停靠纠偏认领；停靠纠偏会发自己的 docking 序号。
        self.awaiting_verdict_seq = 0
        if not self.cloud_sub_active:
            self._wakeup(reason="docking_correction")
        else:
            # 还醒着（例如上一轮丢失恢复没休眠）：只复位完成标志，让它继续尝试。
            self.localization_finished = False
        self.publish_status(
            f"docking_correction start #{self.correction_count} keyword={keyword} "
            f"radius={self.docking_correction_radius_m:.1f}m "
            f"timeout={self.docking_correction_timeout_sec:.1f}s "
            f"max_attempts={self.docking_correction_max_attempts} 详情=[{text}]"
        )
        self.get_logger().info(
            f"docking correction #{self.correction_count} started by keyword='{keyword}' "
            f"radius={self.docking_correction_radius_m:.1f}m"
        )

    # ======================== RViz 手动给定位置 → 局部关键帧搜索 ========================
    def manual_pose_search_callback(self, msg: PoseWithCovarianceStamped) -> None:
        """RViz 2D Pose Estimate（/initialpose）→ 以手动位姿为圆心做局部检索+验证。"""
        pose = msg.pose.pose
        map_t_base = homogeneous(
            quaternion_to_matrix([
                pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w,
            ]),
            np.array([
                pose.position.x, pose.position.y, pose.position.z,
            ], dtype=np.float64),
        )
        frame_id = msg.header.frame_id.strip()
        if frame_id and frame_id != self.map_frame:
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    self.map_frame,
                    frame_id,
                    Time(),
                    timeout=Duration(nanoseconds=100_000_000),
                )
            except TransformException as exc:
                self.publish_status(
                    f"manual_pose_search skip：手动位姿在 frame={frame_id}，"
                    f"无法换算到 {self.map_frame}（{exc}）"
                )
                return
            map_t_base = transform_from_tf(tf_msg) @ map_t_base
        # 手动位姿是 base 系；关键帧数据库里的位置是 map->lidar，用当前 odom 链换算
        # base->lidar 外参。TF 暂不可用时退回恒等（MID-360 外参 xy 偏移仅 5mm）。
        base_t_lidar = np.eye(4, dtype=np.float64)
        try:
            odom_t_base = transform_from_tf(self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, Time(),
                timeout=Duration(nanoseconds=50_000_000),
            ))
            odom_t_lidar = transform_from_tf(self.tf_buffer.lookup_transform(
                self.odom_frame, self.lidar_frame, Time(),
                timeout=Duration(nanoseconds=50_000_000),
            ))
            base_t_lidar = np.linalg.inv(odom_t_base) @ odom_t_lidar
        except TransformException:
            pass
        map_t_lidar = map_t_base @ base_t_lidar
        self.start_manual_pose_search(map_t_base, map_t_lidar)

    def start_manual_pose_search(
        self, map_t_base: np.ndarray, map_t_lidar: np.ndarray
    ) -> None:
        """以手动位姿为圆心启动一轮局部检索（类停靠纠偏，但冷启动也可用）。

        不要求 has_localized_once：手动点击本身提供了搜索圆心，正好用于全局定位失败时
        人工给一个 8m 范围内的粗位置，再由 BEVPlace + verifier 精确定位。
        """
        if self.correction_active:
            # 手动再次点击（或用新圆心重试）：直接结束上一轮，按新圆心重开。
            self._end_correction("preempted_by_manual_pose_search")
        self._cancel_prior_attempts()
        self.manual_search_center_map_t_lidar = map_t_lidar.copy()
        self.correction_active = True
        self.correction_mode = "manual"
        self.correction_attempts = 0
        self.correction_saw_stop = False
        self.correction_result = ""
        self.correction_has_accept = False
        self.correction_count += 1
        self.correction_deadline_wall_sec = (
            self.wall_now_sec() + self.manual_pose_search_timeout_sec
        )
        self.last_attempt_odom_t_lidar = None
        self.last_attempt_stamp = None
        self.last_attempt_wall_sec = None
        self.waiting_motion_status_count = 0
        self.awaiting_verifier = False
        self.awaiting_verdict_seq = 0
        self._skip_moving_log_count = 0
        if not self.cloud_sub_active:
            self._wakeup(reason="manual_pose_search")
        else:
            # 还醒着（全局搜索中途手动给点，或刚定位完）：清掉旧子图，按当前位置重攒
            # 干净帧，并复位完成标志让 try_relocalize 继续跑。
            self.localization_finished = False
            self.awaiting_verifier = False
            self.last_attempt_odom_t_lidar = None
            self.last_attempt_stamp = None
            self.last_attempt_wall_sec = None
            self.last_frame_wall_sec = self.wall_now_sec()
            self.cloud_stall_status_count = 0
            with self._frames_lock:
                self.frames.clear()
            self._prev_frame_odom_t_lidar = None
            self._prev_frame_stamp = None
            self._is_stopped = True
            self._consecutive_static_frames = 0
            self._consecutive_moving_frames = 0
        self.publish_status(
            f"manual_pose_search start #{self.correction_count} "
            f"center_map_xy={map_t_lidar[0, 3]:.2f},{map_t_lidar[1, 3]:.2f} "
            f"radius={self.manual_pose_search_radius_m:.1f}m "
            f"timeout={self.manual_pose_search_timeout_sec:.1f}s "
            f"max_attempts={self.manual_pose_search_max_attempts}"
        )
        self.get_logger().info(
            f"manual pose search #{self.correction_count} started at map "
            f"({map_t_base[0, 3]:.2f}, {map_t_base[1, 3]:.2f}) "
            f"radius={self.manual_pose_search_radius_m:.1f}m"
        )

    # ======================== 方案3：行进中周期纠偏 ========================
    def _running_correction_tick(self) -> None:
        """每 0.5s 看一眼：定位过、车在走、跑够了里程，就发起一轮行进中纠偏。

        为什么用 TF 轮询而不是在点云回调里累计里程：定位成功后点云订阅是销毁的
        （_hibernate），休眠期根本没有点云回调。odom->lidar 的 TF 一直由
        fastlio_odom_to_base_node 以 10Hz 发布，轮询它最省事、也最准。
        """
        if (
            not self.enable_running_correction
            or self.running_correction_mode == "disabled"
        ):
            return
        if self.correction_active:
            return
        # 进程被拉起后的恢复：0.5s 一拍就判断一次，比全局重定位的 relocalization_period_sec
        # 快得多；锚点还在就跳过全局检索，紧接着按行进中纠偏继续做局部修正。
        if not self.has_localized_once:
            self._adopt_existing_map_odom()
            return
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.lidar_frame,
                Time(),
                timeout=Duration(nanoseconds=20_000_000),
            )
        except TransformException:
            return
        odom_t_lidar = transform_from_tf(tf_msg)
        xy = odom_t_lidar[:2, 3].copy()
        if self._running_odom_xy is None:
            self._running_odom_xy = xy
            return
        # 单次跳变保护：TF 抖动/重启会产生几百米假位移，别把它算成里程。
        step = float(np.linalg.norm(xy - self._running_odom_xy))
        self._running_odom_xy = xy
        if step > 2.0:
            return
        self._running_distance_since_correction += step
        if self._running_distance_since_correction < self.running_correction_distance_m:
            return
        now_wall = self.wall_now_sec()
        if now_wall - self.running_last_end_wall_sec < self.running_correction_min_interval_sec:
            return
        self._running_distance_since_correction = 0.0
        self.start_running_correction(now_wall)

    def start_running_correction(self, now_wall: float) -> None:
        """发起一轮「行进中纠偏」：动作和停靠纠偏一样，但不要求停稳、不走全局检索。"""
        if self.correction_active:
            return
        if not self.has_localized_once:
            return
        if self.running_correction_mode == "disabled":
            return
        self.correction_active = True
        self.correction_mode = "running"
        self.correction_attempts = 0
        self.correction_saw_stop = False
        self.correction_result = ""
        self.correction_has_accept = False
        self.correction_count += 1
        self.running_correction_count += 1
        self.correction_deadline_wall_sec = now_wall + self.running_correction_timeout_sec
        # 清掉上一次尝试的基准：车在走，moved_since_last_attempt 会立刻为真，
        # 但清掉更稳（避免上一轮残留时间戳把 retry_period 计算带偏）。
        self.last_attempt_odom_t_lidar = None
        self.last_attempt_stamp = None
        self.last_attempt_wall_sec = None
        self.waiting_motion_status_count = 0
        self._skip_moving_log_count = 0
        self.awaiting_verifier = False
        # 必须重新唤醒：定位成功后点云订阅是销毁的（休眠省 CPU）。
        if not self.cloud_sub_active:
            self._wakeup(reason="running_correction")
        else:
            self.localization_finished = False
        self.publish_status(
            f"running_correction start #{self.running_correction_count} "
            f"radius={self.running_correction_radius_m:.1f}m "
            f"timeout={self.running_correction_timeout_sec:.1f}s "
            f"max_attempts={self.running_correction_max_attempts} "
            f"travel={self.running_correction_distance_m:.1f}m "
            f"mode={self.running_correction_mode}"
        )
        self.get_logger().info(
            f"running correction #{self.running_correction_count} started while driving "
            f"radius={self.running_correction_radius_m:.1f}m"
        )

    # ---- 纠偏参数的按模式取值（"" 之外有 docking / running / manual 三种）----
    def _corr_is_running(self) -> bool:
        return self.correction_mode == "running"

    def _corr_is_manual(self) -> bool:
        return self.correction_mode == "manual"

    def _corr_label(self) -> str:
        if self._corr_is_running():
            return "running_correction"
        if self._corr_is_manual():
            return "manual_pose_search"
        return "docking_correction"

    def _corr_radius_m(self) -> float:
        if self._corr_is_running():
            return self.running_correction_radius_m
        if self._corr_is_manual():
            return self.manual_pose_search_radius_m
        return self.docking_correction_radius_m

    def _corr_refine_radius_m(self) -> float:
        if self._corr_is_running():
            return self.running_correction_refine_radius_m
        if self._corr_is_manual():
            return self.manual_pose_search_refine_radius_m
        return self.docking_correction_refine_radius_m

    def _corr_retry_period_sec(self) -> float:
        if self._corr_is_running():
            return self.running_correction_retry_period_sec
        if self._corr_is_manual():
            return self.manual_pose_search_retry_period_sec
        return self.docking_correction_retry_period_sec

    def _corr_max_attempts(self) -> int:
        if self._corr_is_running():
            return self.running_correction_max_attempts
        if self._corr_is_manual():
            return self.manual_pose_search_max_attempts
        return self.docking_correction_max_attempts

    def _corr_require_stationary(self) -> bool:
        if self._corr_is_running():
            return self.running_correction_require_stationary
        if self._corr_is_manual():
            # 手动点击可能发生在车还在微动/刚停下时，不额外等停稳确认。
            return False
        return self.docking_correction_require_stationary

    def _corr_fallback_to_global(self) -> bool:
        if self._corr_is_running():
            return self.running_correction_fallback_to_global
        if self._corr_is_manual():
            return False
        return self.docking_correction_fallback_to_global

    def _check_correction_deadline(self) -> None:
        """纠偏时限/成功/车辆又开走三种收工条件。"""
        if not self.correction_active:
            return
        # 「真的停稳过」必须由真实静止帧确认：_wakeup() 会把 _is_stopped 预置成 True，
        # 光看它会在「到站判定先于完全停稳」时误判，把还没溜完的纠偏当场掐掉。
        if self._is_stopped and self._consecutive_static_frames >= self.motion_stop_confirm_frames:
            self.correction_saw_stop = True
        elif self.correction_saw_stop and self._corr_require_stationary():
            # 停稳过又动了。
            # 停靠触发条件比较提前（waypoint_docking 在 2m + ±10° 就发「停靠中」），
            # 车可能只是短暂停一下、随后继续开到路径终点再真正停稳（2026-12-17
            # 停靠 #4：触发后 0.7s 车又走了 1m，7s 后才到终点）。这种情况尚未提交过
            # 任何修正尝试时不能直接 abort，否则真正停下后反而不会再触发；
            # 清掉停稳标记、继续等下一次真正停稳（仍受 65s 总时限约束）。
            # 如果已经发起过尝试/已经采纳过样本，或车真的离开停靠点，维持原行为收工。
            if self.correction_attempts == 0 and not self.correction_has_accept:
                self.correction_saw_stop = False
                self.publish_status(
                    f"{self._corr_label()} wait_next_stop：停靠触发后车又移动了，"
                    "尚未提交修正尝试，清掉停稳标记，等下一次真正停稳后再检索"
                )
            else:
                # 停稳过又动了 = 停靠时段结束（或操作员接管），此时再攒不出干净静止帧，
                # 与其挂着每 4s 空转一次 torch+RANSAC，不如收工。
                # 方案3（running）本来就要求「车在走」，这条绝对不能用。
                self._end_correction("abort_moving")
                return
        if self.wall_now_sec() >= self.correction_deadline_wall_sec:
            self._end_correction("timeout")

    def _cancel_prior_attempts(self) -> None:
        # A verifier can still be in registration after this client has given up.
        if self.prior_cancel_pub is not None:
            self.prior_cancel_pub.publish(Int64(data=self.get_clock().now().nanoseconds))

    def _end_correction(self, reason: str) -> None:
        """结束一次纠偏（停靠或行进中）；除 accepted 外都不动 map->odom（由 verifier 决定）。"""
        if not self.correction_active:
            return
        self._cancel_prior_attempts()
        label = self._corr_label()
        max_attempts = self._corr_max_attempts()
        self.correction_active = False
        self.correction_mode = ""
        self.correction_result = reason
        self.awaiting_verifier = False
        if self.awaiting_verdict_seq:
            self._finalize_match_row(
                self.awaiting_verdict_seq, f"correction_end_{reason}", ""
            )
        if label == "running_correction":
            self.running_last_end_wall_sec = self.wall_now_sec()
        self.publish_status(
            f"{label} end reason={reason} attempts={self.correction_attempts}"
            f"/{max_attempts}"
        )
        self.get_logger().info(
            f"correction ({label}) #{self.correction_count} ended: reason={reason} "
            f"attempts={self.correction_attempts}"
        )
        # 收工后重新休眠：挂着点云订阅会让它按静止重试周期空转，白烧 CPU
        # （yaml 里记过一次这种 200% CPU 把 Jetson 压到换页的事故）。
        if self.enable_hibernate_after_localized and self.has_localized_once:
            self.localization_finished = True
            self._hibernate()

    def wall_now_sec(self) -> float:
        """当前墙上时钟（秒）。重试/看门狗一律基于它，不依赖点云 stamp。"""
        return self.get_clock().now().nanoseconds / 1e9

    def cloud_stall_age_sec(self) -> float:
        """距最后一次成功累积点云帧过去了多少秒（墙上时钟）。"""
        return max(0.0, self.wall_now_sec() - self.last_frame_wall_sec)

    def _existing_map_odom_published(self) -> bool:
        """map->odom 现在是否有人在发布（= 验证器还拿着锚点，定位没丢）。

        用它区分两种启动：整机冷启动（还没人锚定，必须全局检索）和进程被拉起
        （锚点还在，直接恢复局部修正即可）。publish_localization_seed 打开时验证器
        交出控制权后就不再发这个 TF，此时只能走全局检索 —— 属于预期行为。
        """
        try:
            self.tf_buffer.lookup_transform(
                self.map_frame, self.odom_frame, Time(), timeout=Duration(seconds=0.05)
            )
            return True
        except TransformException:
            return False

    def _adopt_existing_map_odom(self) -> bool:
        """重启恢复：锚点还在就直接按「已定位」接上，不再做全局检索。返回是否采纳。

        由行进中纠偏的 0.5s tick 每拍尝试（首个 tick 就能采纳，比全局重定位的
        5s 周期快），try_relocalize 里也留一处兜底。
        """
        if self.has_localized_once or not self.resume_from_existing_map_odom:
            return False
        if self.correction_active:
            return False
        if not self._existing_map_odom_published():
            return False
        self.has_localized_once = True
        self.localization_finished = True
        # 重启后立刻来一次局部修正，而不是等车再跑 12m。
        self._running_distance_since_correction = self.running_correction_distance_m
        self.publish_status(
            "检测到 map->odom 仍在发布（验证器锚点还在）：跳过全局重定位，"
            "按已定位恢复，随即做一次局部检索/姿态修正"
        )
        self.get_logger().info(
            "resume_from_existing_map_odom: adopt existing map->odom, "
            "skip global relocalization"
        )
        if self.enable_hibernate_after_localized:
            self._hibernate()
        return True

    def moved_since_last_attempt(self, odom_t_lidar: np.ndarray) -> Tuple[bool, float, float]:
        if self.last_attempt_odom_t_lidar is None:
            return True, float("inf"), float("inf")
        delta = np.linalg.inv(self.last_attempt_odom_t_lidar) @ odom_t_lidar
        translation = float(np.linalg.norm(delta[:2, 3]))
        yaw_deg = abs(math.degrees(yaw_from_transform(delta)))
        moved = translation >= self.retry_translation_m or yaw_deg >= self.retry_yaw_deg
        return moved, translation, yaw_deg

    def _update_motion_state(self, stamp: Time, odom_t_lidar: np.ndarray) -> None:
        """根据相邻帧 odom->lidar 变换差估算速度，检测「移动→停止」跳变并清空运动期子图。

        原始点云不做去畸变，运动期每帧都糊、且用漂移 odom 摆位，拼出的子图会把 BEVPlace
        匹配带偏。停止后清空这些污染帧，只用干净静止帧重建，避免等 8s 滑动窗口自然刷新。
        """
        linear_vel = float("inf")
        angular_vel = float("inf")
        if self._prev_frame_odom_t_lidar is not None and self._prev_frame_stamp is not None:
            dt = (stamp.nanoseconds - self._prev_frame_stamp.nanoseconds) / 1e9
            if dt > 1e-6:
                delta = np.linalg.inv(self._prev_frame_odom_t_lidar) @ odom_t_lidar
                linear_vel = float(np.linalg.norm(delta[:2, 3])) / dt
                angular_vel = abs(yaw_from_transform(delta)) / dt
        self._prev_frame_odom_t_lidar = odom_t_lidar
        self._prev_frame_stamp = stamp

        is_static = (
            linear_vel < self.motion_stop_linear_threshold
            and angular_vel < self.motion_stop_angular_threshold
        )
        if is_static:
            self._consecutive_static_frames += 1
            self._consecutive_moving_frames = 0
        else:
            self._consecutive_moving_frames += 1
            self._consecutive_static_frames = 0

        if self._is_stopped and self._consecutive_moving_frames >= self.motion_stop_confirm_frames:
            self._is_stopped = False
        elif not self._is_stopped and self._consecutive_static_frames >= self.motion_stop_confirm_frames:
            self._is_stopped = True
            with self._frames_lock:
                self.frames.clear()
            self.last_attempt_odom_t_lidar = None
            self.last_attempt_stamp = None
            self.last_attempt_wall_sec = None
            self.awaiting_verifier = False
            self.publish_status(
                "motion_stop_detected：已清空运动期污染子图，等待静止帧重建后立即重定位"
            )

    def resolve_path(self, value: str, base: Optional[Path] = None) -> Path:
        path = Path(str(value))
        if path.is_absolute():
            return path
        return (base if base is not None else self.session_dir) / path

    def _hibernate(self) -> None:
        """定位成功后停止处理点云，省掉 TF 查询 / 子图累积 / torch 的 CPU。

        注意：**不再销毁订阅**。executor_threads>1 用的是 MultiThreadedExecutor，
        在一个回调里 destroy_subscription，另一条线程可能正卡在
        executors._take_subscription 的 `with sub.handle` 里 → rclpy 抛
        InvalidHandle("cannot use Destroyable because destruction was requested")，
        这个异常会从 executor.spin() 冲出来直接结束整个进程。2026-11-13 16:31:21 实测
        就是这样崩的（/tmp/bevplace_relocalization_crash.log），之后 13 分钟没有任何纠偏。
        改成只置标志：DDS 仍在收包，但 cloud_callback 第一行就早退，重活全部跳过。
        """
        if not self.cloud_sub_active:
            return
        self.cloud_sub_active = False
        with self._pending_odom_lock:
            self.pending_odom_frames.clear()
        with self._frames_lock:
            self.frames.clear()
        self.publish_status(
            "BEVPlace++ 已休眠：点云处理已暂停（订阅保留），等待局部跟踪丢失后自动唤醒。"
        )
        self.get_logger().info("BEVPlace++ hibernated: cloud processing stopped (subscription kept)")

    def _wakeup(self, reason: str = "local_tracking_lost") -> None:
        """重新创建点云订阅开始新一轮尝试。

        reason=local_tracking_lost：局部跟踪丢失，重新全局搜索；
        reason=docking_correction：停靠点纠偏，随后只做 odom 附近的局部检索。
        """
        if self.cloud_sub_active:
            return
        # 休眠只暂停处理、保留订阅（见 _hibernate），所以这里通常已经有订阅了，
        # 只有订阅真的不存在时才新建 —— 避免同一话题上挂两条订阅重复收包。
        if self.cloud_sub is None:
            sensor_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=5,
            )
            self.cloud_sub = self.create_subscription(
                PointCloud2, self.pointcloud_topic, self.cloud_callback, sensor_qos,
                callback_group=self.cloud_cb_group)
        self.cloud_sub_active = True
        with self._pending_odom_lock:
            self.pending_odom_frames.clear()
        self.localization_finished = False
        self.awaiting_verifier = False
        self.last_attempt_odom_t_lidar = None
        self.last_attempt_stamp = None
        self.last_attempt_wall_sec = None
        self.attempt_count = 0
        self.waiting_motion_status_count = 0
        self.latest_tf_fallback_count = 0
        # 唤醒后重新计时：断流看门狗以「订阅重建时刻」为基准，避免把休眠期算成断流。
        self.last_frame_wall_sec = self.wall_now_sec()
        self.cloud_stall_status_count = 0
        with self._frames_lock:
            self.frames.clear()
        self._prev_frame_odom_t_lidar = None
        self._prev_frame_stamp = None
        self._is_stopped = True
        self._consecutive_static_frames = 0
        self._consecutive_moving_frames = 0
        if reason == "docking_correction":
            self.publish_status(
                "BEVPlace++ 已唤醒（停靠点纠偏）：重新订阅点云，等待停稳后做 "
                f"{self.docking_correction_radius_m:.1f}m 内局部检索。"
            )
            self.get_logger().info(
                "BEVPlace++ woken up for docking correction: re-subscribed to point cloud"
            )
        elif reason == "running_correction":
            self.publish_status(
                "BEVPlace++ 已唤醒（行进中纠偏，方案3）：重新订阅点云，用行进期子图做 "
                f"{self.running_correction_radius_m:.1f}m 内局部检索。"
            )
            self.get_logger().info(
                "BEVPlace++ woken up for running correction: re-subscribed to point cloud"
            )
        elif reason == "manual_pose_search":
            center = self.manual_search_center_map_t_lidar
            center_txt = (
                f"{center[0, 3]:.2f},{center[1, 3]:.2f}" if center is not None else "unknown"
            )
            self.publish_status(
                "BEVPlace++ 已唤醒（手动给定位置检索）：重新订阅点云，以 "
                f"({center_txt}) 为圆心做 "
                f"{self.manual_pose_search_radius_m:.1f}m 内局部检索。"
            )
            self.get_logger().info(
                "BEVPlace++ woken up for manual pose search: re-subscribed to point cloud"
            )
        else:
            self.publish_status(
                "BEVPlace++ 已唤醒：检测到局部跟踪丢失，重新开始全局搜索。"
            )
            self.get_logger().info(
                "BEVPlace++ woken up: re-subscribed to point cloud for global search"
            )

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
        data.close()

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
        # 数据库静态不变，描述子矩阵预计算一次；top_k 不再每轮重排全库（省去每轮 ~78MB 分配）。
        self.db_desc = np.stack([entry.descriptor for entry in self.database], axis=0)
        # 每个描述子的模平方，top_k 展开式距离要用（见 top_k 里的注释）。只多 10KB。
        self.db_desc_sq = np.einsum("ij,ij->i", self.db_desc, self.db_desc)

    def cloud_callback(self, msg: PointCloud2) -> None:
        # 休眠期订阅仍然保留（销毁它会和 executor 取数据竞争，见 _hibernate），
        # 靠这里第一行早退把处理代价降到一次函数调用。
        if not self.cloud_sub_active:
            return
        stamp = Time.from_msg(msg.header.stamp)
        frame_id = msg.header.frame_id or self.lidar_frame
        tf_msg = self._lookup_odom_tf(frame_id, stamp)
        if tf_msg is not None:
            self.exact_tf_lookup_count += 1
            self._accumulate_cloud(msg, stamp, tf_msg)
            return
        # 按 stamp 还查不到（FAST-LIO 发布 odom 比点云晚约 0.3s）：先挂起，
        # 等 odom TF 追上再用 —— 绝不用「最新 TF」凑时刻（那会把 map->odom 按 v×Δt 配歪）。
        if self.odom_tf_wait_sec > 0.0:
            deadline = self.wall_now_sec() + self.odom_tf_wait_sec
            with self._pending_odom_lock:
                self.pending_odom_frames.append([deadline, msg])
                while len(self.pending_odom_frames) > 30:
                    self.pending_odom_frames.pop(0)
                    self.odom_tf_dropped_count += 1
            self.odom_tf_deferred_count += 1
            if self.odom_tf_deferred_count == 1 or self.odom_tf_deferred_count % 100 == 0:
                self.publish_status(
                    "odom_tf_deferred 点云按 stamp 还没查到 odom TF，先挂起最多 "
                    f"{self.odom_tf_wait_sec:.2f}s 等 FAST-LIO 追上"
                    f"（精确/挂起/回退/丢弃={self.exact_tf_lookup_count}/"
                    f"{self.odom_tf_deferred_count}/{self.latest_tf_fallback_count}/"
                    f"{self.odom_tf_dropped_count}）"
                )
            return
        self._fallback_latest_tf_or_drop(msg, frame_id, stamp, "未挂起等待（odom_tf_wait_sec=0）")

    def _lookup_odom_tf(self, frame_id: str, stamp: Time):
        """按 stamp 精确查 odom->lidar；查不到返回 None（不抛异常）。"""
        try:
            return self.tf_buffer.lookup_transform(
                self.odom_frame,
                frame_id,
                stamp,
                timeout=Duration(nanoseconds=20_000_000),
            )
        except TransformException:
            return None

    def _retry_pending_odom_frames(self) -> None:
        """把「等 odom TF 追上」的帧补进子图；超时的按策略回退或丢弃。"""
        if not self.pending_odom_frames or not self.cloud_sub_active:
            return
        with self._pending_odom_lock:
            pending, self.pending_odom_frames = self.pending_odom_frames, []
        now = self.wall_now_sec()
        keep = []
        for deadline, msg in pending:
            stamp = Time.from_msg(msg.header.stamp)
            frame_id = msg.header.frame_id or self.lidar_frame
            tf_msg = self._lookup_odom_tf(frame_id, stamp)
            if tf_msg is not None:
                self.exact_tf_lookup_count += 1
                self._accumulate_cloud(msg, stamp, tf_msg)
            elif now <= deadline:
                keep.append([deadline, msg])
            else:
                self._fallback_latest_tf_or_drop(msg, frame_id, stamp, "等待 odom TF 超时")
        if keep:
            with self._pending_odom_lock:
                self.pending_odom_frames = keep + self.pending_odom_frames

    def _fallback_latest_tf_or_drop(self, msg: PointCloud2, frame_id: str, stamp: Time,
                                    why: str) -> None:
        if not self.use_latest_tf_on_extrapolation:
            self.odom_tf_dropped_count += 1
            self.publish_status(
                f"{why}：点云 {self.odom_frame}->{frame_id} 的 TF 查不到，丢帧"
                f"（精确/挂起/回退/丢弃={self.exact_tf_lookup_count}/"
                f"{self.odom_tf_deferred_count}/{self.latest_tf_fallback_count}/"
                f"{self.odom_tf_dropped_count}）"
            )
            return
        # 回退到「缓冲里最新的 TF」是最后手段：它配的**不是**这一帧对应的时刻，
        # 于是 map->odom 会被按「速度 × 错位时间」固化偏差。正常不该走到这里。
        tf_msg = self._lookup_odom_tf(frame_id, Time())
        if tf_msg is None:
            self.odom_tf_dropped_count += 1
            self.publish_status(f"{why}：最新 TF 也查不到 {self.odom_frame}->{frame_id}，丢帧")
            return
        self.latest_tf_fallback_count += 1
        if self.latest_tf_fallback_count == 1 or self.latest_tf_fallback_count % 20 == 0:
            self.publish_status(
                "warn 点云按 stamp 查不到 odom TF，已回退用最新 TF（时刻错位，精度不可保证）："
                f"{why}；精确/挂起/回退/丢弃={self.exact_tf_lookup_count}/"
                f"{self.odom_tf_deferred_count}/{self.latest_tf_fallback_count}/"
                f"{self.odom_tf_dropped_count}"
            )
        self._accumulate_cloud(msg, stamp, tf_msg)

    def _accumulate_cloud(self, msg: PointCloud2, stamp: Time, tf_msg) -> None:
        """把一帧按给定的 odom 位姿累积进子图（帧/odom 已配对好）。"""
        if not self.cloud_sub_active:
            return
        points_lidar = pointcloud2_xyz(msg)
        if points_lidar.shape[0] == 0:
            return
        odom_t_lidar = transform_from_tf(tf_msg)
        points_odom = transform_points(odom_t_lidar, points_lidar)
        # 断流看门狗：只要成功累积一帧就打点，并用墙上时钟判活（点云 stamp 不可靠）。
        arrival_wall_sec = self.wall_now_sec()
        self.last_frame_wall_sec = arrival_wall_sec
        self.cloud_stall_status_count = 0
        self.cloud_received_once = True
        with self._frames_lock:
            self.frames.append(FrameRecord(
                stamp, odom_t_lidar, points_odom.astype(np.float32, copy=False), arrival_wall_sec))
            while len(self.frames) > self.max_accumulated_frames:
                self.frames.popleft()

        if self.enable_motion_stop_submap_reset:
            self._update_motion_state(stamp, odom_t_lidar)

    def build_current_local_bev(self) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, Time]]:
        # 取一次快照再干活：点云回调和本函数现在跑在不同线程上，直接用 self.frames 的话，
        # 建图期间它可能被 cloud_callback 追加/裁剪、或被「移动→停止」清空（IndexError）。
        with self._frames_lock:
            frames = list(self.frames)
        if len(frames) < self.min_accumulated_frames:
            self.publish_status(f"waiting_local_submap frames={len(frames)}")
            return None
        now_wall = self.wall_now_sec()
        latest = frames[-1]
        # 内容年龄闸门：最新帧都太旧说明本节点积压了（torch 推理/RANSAC 把回调队列压住），
        # 此时子图描述的是「几秒前的位置」，配出来的位姿不能当锚点用。宁可不定位。
        if self.enable_submap_age_guard and latest.arrival_wall_sec > 0.0:
            latest_age = now_wall - latest.arrival_wall_sec
            if latest_age > self.max_frame_age_sec:
                self.stale_submap_status_count += 1
                if self.stale_submap_status_count % 5 == 1:
                    self.publish_status(
                        f"skip_stale_submap：最新点云帧已 {latest_age:.1f}s 旧"
                        f"（上限 {self.max_frame_age_sec:.1f}s，frames={len(frames)}），"
                        "本节点积压/点云断流时不拿旧子图去配位姿，避免把 map->odom 锚点带偏。"
                    )
                return None
        cutoff = latest.stamp.nanoseconds - int(self.local_submap_duration_sec * 1e9)
        selected = [frame for frame in frames if frame.stamp.nanoseconds >= cutoff]
        if self.enable_submap_age_guard:
            # 同时剔除「虽然还在时间窗内、但内容已经很旧」的帧（积压后 stamp 与墙钟脱节）。
            selected = [
                frame for frame in selected
                if frame.arrival_wall_sec <= 0.0
                or (now_wall - frame.arrival_wall_sec) <= self.max_frame_age_sec
            ]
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
        # 显式释放 CUDA 张量，避免依赖引用计数延迟回收。
        del tensor, local_feat, global_desc
        # Jetson 是 CPU/GPU 统一内存：PyTorch 的 CUDA caching allocator 只把空闲块标记为空闲、
        # 不还给系统，RSS 高水位会一路抬高最终触发 OOM。推理本就有 .cpu() 同步点，这里
        # 每次释放一次缓存，代价可忽略；若担心吞吐可改为每 N 次释放一次。
        self.torch.cuda.empty_cache()
        return normalize_descriptors(desc)[0], local

    def ensure_entry_local_feat(self, entry: DatabaseEntry) -> np.ndarray:
        # npz 预存了 local_feat 就直接复用。
        if entry.local_feat is not None:
            return entry.local_feat
        # 现场推理 + **有界** LRU 缓存。为什么必须有界：每个 local_feat 是 (1,128,201,201)
        # float32 ≈ 20.7MB，132 个关键帧全缓存要 2.7GB —— 这台 Jetson 是 CPU/GPU 统一内存，
        # 那正是当初「不写回 entry」要躲的 OOM。但有界缓存是安全的：真正反复命中的只有排名靠前的
        # 那几个关键帧（现场实测每轮都是同一个 candidate_id=8 胜出），保留最近 N 个就够。
        # 收益：省掉每轮每候选一次 CUDA 前向（实测 0.090s/次 × 最多 top_k 次）+ 一次 empty_cache。
        key = int(entry.keyframe_id)
        if self.local_feat_cache_size > 0:
            with self.local_feat_cache_lock:
                cached = self.local_feat_cache.get(key)
                if cached is not None:
                    self.local_feat_cache.move_to_end(key)
                    self.local_feat_cache_hits += 1
                    return cached
        _, local_feat = self.infer_features(entry.image)
        if self.local_feat_cache_size > 0:
            with self.local_feat_cache_lock:
                self.local_feat_cache[key] = local_feat
                self.local_feat_cache_misses += 1
                while len(self.local_feat_cache) > self.local_feat_cache_size:
                    # last=False → 淘汰最久未用的那个（LRU）。
                    self.local_feat_cache.popitem(last=False)
        return local_feat

    def top_k(
        self,
        descriptor: np.ndarray,
        allowed_indices: Optional[np.ndarray] = None,
    ) -> List[Tuple[DatabaseEntry, float]]:
        db_desc = self.db_desc
        # 距离用 |a|² - 2a·b + |b|² 展开成一次 sgemv，而不是 (db - q)**2：后者要现建一个
        # (关键帧数, 描述子维) 的临时矩阵——本 session 2585×8192 float32 = 81MB，**2 又是一份，
        # 峰值 +162MB（实测 RSS 1683→1855 的跳变就是它），而且它落在大对象的 malloc 上，
        # 峰值会留在进程高水位里。展开式只产生一个 len(关键帧数) 的向量，结果与平方距离等价。
        # db_desc_sq 在 load_database 里算好；这里兜底处理老代码/单测里没有它的情形。
        db_sq = getattr(self, "db_desc_sq", None)
        if db_sq is None or db_sq.shape[0] != db_desc.shape[0]:
            db_sq = self.db_desc_sq = np.einsum("ij,ij->i", db_desc, db_desc)
        query = np.ascontiguousarray(descriptor.reshape(-1), dtype=np.float32)
        distances = db_sq - 2.0 * (db_desc @ query) + float(query @ query)
        np.maximum(distances, 0.0, out=distances)  # 抵消浮点抵消产生的 -1e-7
        if allowed_indices is not None:
            allowed = np.asarray(allowed_indices, dtype=np.int64)
            if allowed.size == 0:
                return []
            candidate_indices = allowed[np.argsort(distances[allowed])]
        else:
            candidate_indices = np.argsort(distances)
        # 按描述子距离从近到远挑候选；开启空间去重时，与已选候选平面距离小于
        # candidate_min_separation_m 的关键帧直接跳过，避免 top-K 全是同一地点的
        # 相邻重复关键帧（库关键帧间距约 0.2m，原本 top-16 常只是同一点前后 3m 的 16 帧）。
        selected: List[int] = []
        selected_xy: List[np.ndarray] = []
        separation = self.candidate_min_separation_m
        separation_sq = separation * separation
        for index in candidate_indices:
            db_index = int(index)
            if separation > 0.0:
                xy = self.database[db_index].map_t_lidar[:2, 3]
                too_close = False
                for chosen_xy in selected_xy:
                    delta = xy - chosen_xy
                    if float(delta[0] * delta[0] + delta[1] * delta[1]) < separation_sq:
                        too_close = True
                        break
                if too_close:
                    continue
                selected_xy.append(xy)
            selected.append(db_index)
            if len(selected) >= self.top_k_candidates:
                break
        return [(self.database[i], float(distances[i])) for i in selected]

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
        self,
        descriptor: np.ndarray,
        odom_t_lidar: np.ndarray,
        correction_mode: bool = False,
    ) -> Tuple[str, List[Tuple[DatabaseEntry, float]]]:
        """选择检索范围：定位成功后的重定位用里程计实时位姿限定附近关键帧，否则全局检索。

        correction_mode=True（停靠点纠偏）时强制走局部检索，半径换成
        docking_correction_radius_m，且**不看 has_localized_once**：纠偏的圆心是
        「当前 map->odom × 当前 odom 位姿」，只要 TF 在就成立。
        """
        local_mode = correction_mode or (self.enable_odom_local_search and self.has_localized_once)
        search_info = {
            "search_mode": "",
            "nearby_count": 0,
            "radius_m": 0.0,
            "center_x": 0.0,
            "center_y": 0.0,
        }
        if local_mode:
            search_info["search_mode"] = "local"
            radius = self._corr_radius_m() if correction_mode else self.local_search_radius_m
            search_info["radius_m"] = round(float(radius), 2)
            refine_radius = self._corr_refine_radius_m()
            if correction_mode and self.correction_has_accept and refine_radius > 0.0:
                # 本次纠偏已有一个样本过门：后续只在前一结果附近确认，不再重新赌一个地点。
                radius = min(radius, refine_radius)
                search_info["radius_m"] = round(float(radius), 2)
            fallback_to_global = (
                self._corr_fallback_to_global()
                if correction_mode
                else self.local_search_fallback_to_global
            )
            if (
                correction_mode
                and self._corr_is_manual()
                and not self.correction_has_accept
                and self.manual_search_center_map_t_lidar is not None
            ):
                # 手动给定位置：第一轮以 RViz 点击的位姿为圆心，不依赖 map->odom
                # （冷启动时 map->odom 还不存在，这正是该模式要解决的场景）。
                map_t_lidar = self.manual_search_center_map_t_lidar
            else:
                map_t_lidar = self.estimate_current_map_position(odom_t_lidar)
                if (
                    map_t_lidar is None
                    and correction_mode
                    and self._corr_is_manual()
                    and self.manual_search_center_map_t_lidar is not None
                ):
                    # 已采纳过一个样本但 map->odom TF 还没追上：继续用手动圆心。
                    map_t_lidar = self.manual_search_center_map_t_lidar
            if map_t_lidar is not None:
                search_info["center_x"] = round(float(map_t_lidar[0, 3]), 3)
                search_info["center_y"] = round(float(map_t_lidar[1, 3]), 3)
                nearby = self.nearby_keyframe_indices(map_t_lidar, radius)
                search_info["nearby_count"] = int(nearby.size)
                if nearby.size > 0:
                    self.publish_status(
                        f"odom_local_search nearby={nearby.size} radius={radius:.1f}m "
                        f"center={map_t_lidar[0, 3]:.2f},{map_t_lidar[1, 3]:.2f}"
                        f"{' correction=true' if correction_mode else ''}"
                        f"{' manual=true' if correction_mode and self._corr_is_manual() else ''}"
                    )
                    self._last_search_info = search_info
                    return "local", self.top_k(descriptor, allowed_indices=nearby)
                self.publish_status(
                    f"odom_local_search empty nearby=0 radius={radius:.1f}m "
                    f"fallback_to_global={fallback_to_global}"
                    f"{' correction=true' if correction_mode else ''}"
                )
                if not fallback_to_global:
                    self._last_search_info = search_info
                    return "local", []
            else:
                if correction_mode:
                    # 纠偏必须是「就地小修」，没有 map->odom 就没有圆心，宁可放弃。
                    self.publish_status(f"{self._corr_label()} abort_no_map_to_odom：TF 不可用")
                    self._last_search_info = search_info
                    return "local", []
                self.publish_status("odom_local_search map->odom 不可用，改用全局检索。")
        search_info["search_mode"] = "global"
        self._last_search_info = search_info
        return "global", self.top_k(descriptor)

    def score_retrieval(
        self,
        query_image: np.ndarray,
        query_local_feat: np.ndarray,
        odom_t_lidar: np.ndarray,
        retrieval: Sequence[Tuple[DatabaseEntry, float]],
        stage: str = "primary",
    ) -> Tuple[List[CandidateResult], int, List[Dict[str, object]]]:
        candidates: List[CandidateResult] = []
        diagnostics: List[Dict[str, object]] = []
        fallback_count = 0
        for entry, distance in retrieval:
            diag: Dict[str, object] = {
                "stage": stage,
                "id": int(entry.keyframe_id),
                "desc": round(float(distance), 4),
                "x": round(float(entry.map_t_lidar[0, 3]), 2),
                "y": round(float(entry.map_t_lidar[1, 3]), 2),
            }
            if distance > self.max_descriptor_distance:
                diag["skip"] = "desc_threshold"
                diagnostics.append(diag)
                continue
            db_t_query, inliers, ratio = self.estimate_bev_ransac(query_image, query_local_feat, entry)
            diag["inliers"] = int(inliers)
            diag["ratio"] = round(float(ratio), 3)
            if db_t_query is None:
                self.publish_status(
                    f"reject_ransac id={entry.keyframe_id} desc={distance:.4f} inliers={inliers} ratio={ratio:.2f}"
                )
                if not self.enable_descriptor_gicp_fallback or fallback_count >= self.descriptor_gicp_fallback_top_k:
                    diag["src"] = "ransac_fail"
                    diagnostics.append(diag)
                    continue
                # 全局描述子只确定地点。先把数据库关键帧位姿作为位置初值，
                # 航向不确定性由 verifier 的多 yaw small_gicp 搜索处理。
                db_t_query = np.eye(4, dtype=np.float64)
                fallback_count += 1
                initial_source = "descriptor_keyframe"
                diag["fallback"] = True
            else:
                initial_source = "rein_ransac"
            diag["src"] = initial_source
            diagnostics.append(diag)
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
        return candidates, fallback_count, diagnostics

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

    # ======================== 每次匹配尝试的 CSV 日志 ========================
    def _submap_stats(self) -> Dict[str, float]:
        """当前累积子图的帧数/时间跨度/传感器位移跨度（用于和离线库对照）。"""
        with self._frames_lock:
            frames = list(self.frames)
        if not frames:
            return {"frames": 0, "span_sec": 0.0, "span_xy_m": 0.0, "frame_age_sec": 0.0}
        latest = frames[-1]
        now_wall = self.wall_now_sec()
        cutoff = latest.stamp.nanoseconds - int(self.local_submap_duration_sec * 1e9)
        window = [f for f in frames if f.stamp.nanoseconds >= cutoff]
        if self.enable_submap_age_guard:
            window = [
                f for f in window
                if f.arrival_wall_sec <= 0.0
                or (now_wall - f.arrival_wall_sec) <= self.max_frame_age_sec
            ]
        if not window:
            window = [latest]
        stamps = [f.stamp.nanoseconds for f in window]
        span_sec = (max(stamps) - min(stamps)) / 1e9 if len(window) > 1 else 0.0
        ref = latest.odom_t_lidar[:2, 3]
        rel = np.array([f.odom_t_lidar[:2, 3] - ref for f in window], dtype=np.float64)
        if len(window) > 1:
            diff = rel[:, None, :] - rel[None, :, :]
            span_xy_m = float(np.sqrt(np.sum(diff * diff, axis=-1)).max())
        else:
            span_xy_m = 0.0
        frame_age = (
            max(0.0, now_wall - latest.arrival_wall_sec)
            if latest.arrival_wall_sec > 0.0 else 0.0
        )
        return {
            "frames": len(window),
            "span_sec": round(span_sec, 3),
            "span_xy_m": round(span_xy_m, 3),
            "frame_age_sec": round(frame_age, 3),
        }

    def _nearest_spatial_keyframe_entries(
        self,
        center_xy: np.ndarray,
        radius_m: float,
        limit: int,
    ) -> List[DatabaseEntry]:
        """按 map 平面距离取离圆心最近的 limit 个关键帧（位置去重避免相邻重复帧）。"""
        if limit <= 0 or not self.database:
            return []
        positions = np.array(
            [entry.map_t_lidar[:2, 3] for entry in self.database], dtype=np.float64
        )
        distances = np.linalg.norm(positions - center_xy[None, :], axis=1)
        order = np.argsort(distances)
        selected: List[DatabaseEntry] = []
        selected_xy: List[np.ndarray] = []
        separation = self.candidate_min_separation_m
        separation_sq = separation * separation
        for index in order:
            if float(distances[int(index)]) > radius_m:
                break
            xy = positions[int(index)]
            if separation > 0.0:
                too_close = False
                for chosen_xy in selected_xy:
                    delta = xy - chosen_xy
                    if float(delta[0] * delta[0] + delta[1] * delta[1]) < separation_sq:
                        too_close = True
                        break
                if too_close:
                    continue
                selected_xy.append(xy)
            selected.append(self.database[int(index)])
            if len(selected) >= limit:
                break
        return selected

    def _build_nearest_keyframe_candidates(
        self,
        descriptor: np.ndarray,
        query_image: np.ndarray,
        query_local_feat: np.ndarray,
        odom_t_lidar: np.ndarray,
        search_info: Dict[str, object],
    ) -> Tuple[List[CandidateResult], List[Dict[str, object]]]:
        """为局部搜索预留一半 GICP 名额：取圆心附近空间最近的关键帧作为候选。"""
        if self.nearest_keyframe_quota_ratio <= 0.0:
            return [], []
        if search_info.get("search_mode") != "local":
            return [], []
        try:
            center_x = float(search_info["center_x"])
            center_y = float(search_info["center_y"])
            radius_m = float(search_info["radius_m"])
        except (KeyError, TypeError, ValueError):
            return [], []
        if radius_m <= 0.0:
            return [], []
        slots = min(self.verifier_candidate_slots, max(1, self.top_k_candidates))
        quota = int(round(slots * self.nearest_keyframe_quota_ratio))
        if quota <= 0:
            return [], []
        entries = self._nearest_spatial_keyframe_entries(
            np.array([center_x, center_y], dtype=np.float64), radius_m, quota
        )
        current_map_pose = self.estimate_current_map_position(odom_t_lidar)
        results: List[CandidateResult] = []
        diagnostics: List[Dict[str, object]] = []
        for entry in entries:
            try:
                diff = entry.descriptor.astype(np.float32) - descriptor.astype(np.float32)
                desc_dist = float(np.sum(diff * diff))
            except Exception:
                desc_dist = float("nan")
            db_t_query, inliers, ratio = self.estimate_bev_ransac(
                query_image, query_local_feat, entry
            )
            diag: Dict[str, object] = {
                "stage": "nearest_quota",
                "id": int(entry.keyframe_id),
                "desc": round(desc_dist, 4) if math.isfinite(desc_dist) else "",
                "x": round(float(entry.map_t_lidar[0, 3]), 2),
                "y": round(float(entry.map_t_lidar[1, 3]), 2),
                "inliers": int(inliers),
                "ratio": round(float(ratio), 3),
                "nearest": True,
            }
            if db_t_query is None:
                # RANSAC 失败时用关键帧位置作为初值；朝向优先沿用当前 map 位姿的
                # 航向（停靠点原地转向后车头朝向可能和建图关键帧差很多，旧版直接
                # 用关键帧朝向会被 verifier ±5° yaw 搜索限制卡死）。
                if current_map_pose is not None:
                    desired = planar_transform(
                        float(entry.map_t_lidar[0, 3]),
                        float(entry.map_t_lidar[1, 3]),
                        yaw_from_transform(current_map_pose),
                    )
                    db_t_query = np.linalg.inv(entry.map_t_lidar) @ desired
                    diag["fallback_yaw"] = "current_map"
                else:
                    db_t_query = np.eye(4, dtype=np.float64)
                    diag["fallback_yaw"] = "keyframe"
                initial_source = "nearest_keyframe"
                diag["fallback"] = True
            else:
                initial_source = "nearest_ransac"
            diag["src"] = initial_source
            diagnostics.append(diag)
            map_t_lidar = entry.map_t_lidar @ db_t_query
            map_t_odom = map_t_lidar @ np.linalg.inv(odom_t_lidar)
            planar_map_t_odom = planar_transform(
                float(map_t_odom[0, 3]),
                float(map_t_odom[1, 3]),
                yaw_from_transform(map_t_odom),
            )
            results.append(
                CandidateResult(
                    entry,
                    desc_dist if math.isfinite(desc_dist) else 999.0,
                    inliers,
                    ratio,
                    db_t_query,
                    map_t_lidar,
                    planar_map_t_odom,
                    initial_source,
                )
            )
        return results, diagnostics

    def _merge_candidates_with_quota(
        self,
        descriptor_candidates: Sequence[CandidateResult],
        nearest_candidates: Sequence[CandidateResult],
    ) -> List[CandidateResult]:
        """前 verifier_candidate_slots 个里给最近关键帧留 quota 个名额，其余按描述子顺序。"""
        slots = min(self.verifier_candidate_slots, max(1, self.top_k_candidates))
        ordered: List[CandidateResult] = []
        seen_ids = set()
        for candidate in nearest_candidates[:slots]:
            kid = int(candidate.entry.keyframe_id)
            if kid in seen_ids:
                continue
            ordered.append(candidate)
            seen_ids.add(kid)
        for candidate in descriptor_candidates:
            if len(ordered) >= slots:
                break
            kid = int(candidate.entry.keyframe_id)
            if kid in seen_ids:
                continue
            ordered.append(candidate)
            seen_ids.add(kid)
        for candidate in descriptor_candidates:
            if len(ordered) >= self.top_k_candidates:
                break
            kid = int(candidate.entry.keyframe_id)
            if kid in seen_ids:
                continue
            ordered.append(candidate)
            seen_ids.add(kid)
        return ordered

    def _new_match_row(
        self,
        attempt_mode: str,
        attempt_label: str,
        attempt_number: int,
        stats: Dict[str, float],
        query_points: int,
        query_bev_nonzero: int,
        node_elapsed_sec: float,
        search_info: Dict[str, object],
        retrieval_count: int,
        fallback_used: bool,
        fallback_count: int,
        candidate_debug: List[Dict[str, object]],
        candidates: Sequence[CandidateResult],
    ) -> Dict[str, object]:
        row: Dict[str, object] = {col: "" for col in MATCH_LOG_COLUMNS}
        row.update({
            "run_id": self.match_log_run_id,
            "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
            "event": "attempt",
            "attempt_number": int(attempt_number),
            "mode": attempt_mode,
            "attempt_label": attempt_label,
            "frames": stats["frames"],
            "frame_age_sec": stats["frame_age_sec"],
            "submap_span_sec": stats["span_sec"],
            "submap_span_xy_m": stats["span_xy_m"],
            "query_points": int(query_points),
            "query_bev_nonzero": int(query_bev_nonzero),
            "search_mode": search_info.get("search_mode", ""),
            "nearby_count": search_info.get("nearby_count", ""),
            "retrieval_count": int(retrieval_count),
            "radius_m": search_info.get("radius_m", ""),
            "center_x": search_info.get("center_x", ""),
            "center_y": search_info.get("center_y", ""),
            "fallback_used": bool(fallback_used),
            "fallback_count": int(fallback_count),
            "ransac_pass_count": sum(
                1
                for candidate in candidates
                if candidate.initial_source in ("rein_ransac", "nearest_ransac")
            ),
            "node_elapsed_sec": round(float(node_elapsed_sec), 3),
            "candidate_details": json.dumps(
                candidate_debug, ensure_ascii=False, separators=(",", ":")
            ),
        })
        if candidates:
            best = candidates[0]
            row.update({
                "best_candidate_id": int(best.entry.keyframe_id),
                "best_desc": round(float(best.descriptor_distance), 4),
                "best_inliers": int(best.ransac_inliers),
                "best_ratio": round(float(best.ransac_ratio), 3),
                "best_initial": best.initial_source,
                "best_map_odom_x": round(float(best.map_t_odom[0, 3]), 3),
                "best_map_odom_y": round(float(best.map_t_odom[1, 3]), 3),
                "best_map_odom_yaw_deg": round(
                    math.degrees(yaw_from_transform(best.map_t_odom)), 3
                ),
            })
        return row

    def _lookup_map_t_odom_matrix(self) -> Optional[np.ndarray]:
        """取当前 anchor map->odom（用于计算本次修正前后机器人 map 位姿的变化）。"""
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.odom_frame,
                Time(),
                timeout=Duration(nanoseconds=50_000_000),
            )
        except TransformException:
            return None
        return transform_from_tf(tf_msg)

    def _write_match_row_locked(self, row: Dict[str, object]) -> None:
        if not self.enable_match_log or self.match_log_writer is None:
            return
        try:
            self.match_log_writer.writerow(
                {col: row.get(col, "") for col in MATCH_LOG_COLUMNS}
            )
            if self.match_log_file is not None:
                self.match_log_file.flush()
        except Exception as exc:
            self.enable_match_log = False
            self.get_logger().warn(
                f"BEVPlace match log write failed ({type(exc).__name__}: {exc})，"
                "后续不再写匹配 CSV"
            )

    def _write_match_row(self, row: Dict[str, object]) -> None:
        with self.match_log_lock:
            self._write_match_row_locked(row)

    def _finalize_match_row(self, seq: int, result: str, detail: str) -> None:
        """把已提交尝试的 verifier 结论补进对应行并落盘。"""
        with self.match_log_lock:
            pending = self._pending_match_rows.pop(int(seq), None)
            if pending is None:
                prior = self._resolved_match_rows.get(int(seq))
                if prior is None:
                    return
                row = dict(prior["row"])
                row["event"] = "late_verdict"
                for column in (
                    "verifier_result", "verdict_latency_sec", "verifier_rank",
                    "verifier_candidate_id", "fitness", "overlap", "overlap_st",
                    "overlap_ts", "yaw_corr", "z_fix", "runner_id", "runner_sep",
                    "agg", "published", "verifier_map_odom_x", "verifier_map_odom_y",
                    "verifier_map_odom_yaw_deg", "published_map_odom_x",
                    "published_map_odom_y", "published_map_odom_yaw_deg",
                    "correction_dx_m", "correction_dy_m", "correction_dyaw_deg",
                    "yaw_only", "yaw_raw_delta_deg", "yaw_applied_delta_deg",
                    "xy_withheld_m", "verdict_detail",
                ):
                    row[column] = ""
                pending = {
                    "row": row,
                    "published_wall_sec": prior.get("published_wall_sec", self.wall_now_sec()),
                    "anchor_before_matrix": prior.get("anchor_before_matrix"),
                    "odom_t_lidar": prior.get("odom_t_lidar"),
                }
            row = pending["row"]
            row["verifier_result"] = result
            row["timestamp"] = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            published_wall = float(pending.get("published_wall_sec", self.wall_now_sec()))
            row["verdict_latency_sec"] = round(
                max(0.0, self.wall_now_sec() - published_wall), 3
            )
            if detail:
                row["verdict_detail"] = detail
            if "bevplace_verifier accept" in (detail or ""):
                patterns = {
                    "verifier_rank": r"\brank=(\d+)",
                    "verifier_candidate_id": r"\bcandidate_id=(\d+)",
                    "fitness": r"\bfitness=([-+0-9.eE]+)",
                    "overlap": r"\boverlap=([-+0-9.eE]+)",
                    "overlap_st": r"\boverlap_st=([-+0-9.eE]+)",
                    "overlap_ts": r"\boverlap_ts=([-+0-9.eE]+)",
                    "yaw_corr": r"\byaw_corr=([-+0-9.eE]+)",
                    "z_fix": r"\bz_fix=([-+0-9.eE]+)",
                    "runner_id": r"\brunner_id=(\d+)",
                    "runner_sep": r"\brunner_sep=([-+0-9.eE]+)",
                    "agg": r"\bagg=(\d+/\d+)",
                }
                for column, pattern in patterns.items():
                    match = re.search(pattern, detail)
                    if match:
                        row[column] = match.group(1)
                published_match = re.search(r"\bpublished=(true|false)", detail)
                if published_match:
                    row["published"] = published_match.group(1)
                for key, prefix in (
                    ("map_odom_xyzyaw", "verifier_map_odom"),
                    ("pub_xyzyaw", "published_map_odom"),
                ):
                    vec_match = re.search(rf"\b{key}=\[([^\]]+)\]", detail)
                    if not vec_match:
                        continue
                    parts = [p.strip() for p in vec_match.group(1).split(",")]
                    if len(parts) < 4:
                        continue
                    try:
                        vx, vy, vyaw = float(parts[0]), float(parts[1]), float(parts[3])
                    except ValueError:
                        continue
                    row[f"{prefix}_x"] = round(vx, 3)
                    row[f"{prefix}_y"] = round(vy, 3)
                    row[f"{prefix}_yaw_deg"] = round(vyaw, 3)
                if "yaw_only=on" in detail:
                    row["yaw_only"] = True
                    for column, pattern in (
                        ("yaw_raw_delta_deg", r"\bdyaw_raw=([-+0-9.eE]+)deg"),
                        ("yaw_applied_delta_deg", r"\bdyaw_applied=([-+0-9.eE]+)deg"),
                        ("xy_withheld_m", r"\bxy_withheld=([-+0-9.eE]+)m"),
                    ):
                        match = re.search(pattern, detail)
                        if match:
                            row[column] = match.group(1)
                # 定位修正效果 = 本轮实际发布的 map->odom 目标值作用在机器人位上后，
                # 相对本轮开始前 anchor 的位移/航向变化（车静止时即锚点变化量）。
                try:
                    pub_x = float(row.get("published_map_odom_x", ""))
                    pub_y = float(row.get("published_map_odom_y", ""))
                    pub_yaw = float(row.get("published_map_odom_yaw_deg", ""))
                    anchor = pending.get("anchor_before_matrix")
                    odom_t_lidar = pending.get("odom_t_lidar")
                    if anchor is not None and odom_t_lidar is not None:
                        pub_matrix = planar_transform(pub_x, pub_y, math.radians(pub_yaw))
                        pose_before = anchor @ odom_t_lidar
                        pose_after = pub_matrix @ odom_t_lidar
                        dyaw_deg = math.degrees(
                            yaw_from_transform(pose_after) - yaw_from_transform(pose_before)
                        )
                        dyaw_deg = (dyaw_deg + 180.0) % 360.0 - 180.0
                        row["correction_dx_m"] = round(
                            float(pose_after[0, 3] - pose_before[0, 3]), 3
                        )
                        row["correction_dy_m"] = round(
                            float(pose_after[1, 3] - pose_before[1, 3]), 3
                        )
                        row["correction_dyaw_deg"] = round(dyaw_deg, 3)
                except (TypeError, ValueError):
                    pass
            self._write_match_row_locked(row)
            self._resolved_match_rows[int(seq)] = {
                "row": dict(row),
                "published_wall_sec": published_wall,
                "anchor_before_matrix": pending.get("anchor_before_matrix"),
                "odom_t_lidar": pending.get("odom_t_lidar"),
            }
            if len(self._resolved_match_rows) > 200:
                self._resolved_match_rows.pop(next(iter(self._resolved_match_rows)))

    def _record_verifier_verdict(self, verdict_seq: Optional[int], text: str) -> None:
        if "bevplace_verifier accept" in text:
            result = "accept"
        elif "bevplace_verifier reject" in text:
            result = "reject"
        elif "bevplace_verifier consistency_pending" in text:
            result = "consistency_pending"
        elif "bevplace_verifier consistency_reject" in text:
            result = "consistency_reject"
        else:
            return
        seq = verdict_seq if verdict_seq is not None else self.awaiting_verdict_seq
        if seq is None:
            return
        seq = int(seq)
        if seq <= 0:
            return
        self._finalize_match_row(seq, result, text)

    def try_relocalize(self) -> None:
        if self.localization_finished or not self.cloud_sub_active:
            return
        # 进程被拉起后的恢复：锚点还在就直接接上（主路径是 0.5s 的行进纠偏 tick，
        # 这里只是兜底 —— 例如行进纠偏被关掉、或 tick 那拍 TF 还没到位）。
        if self._adopt_existing_map_odom():
            return
        # 停靠点纠偏的三种收工条件（超时/成功/车又开走）在每轮开头判一次。
        self._check_correction_deadline()
        if self.localization_finished or not self.cloud_sub_active:
            return
        # 点云断流看门狗：没有新点云时「静止重试」只是空转，必须显式报错而不是静默等待。
        # 典型场景：雷达驱动被 OOM 杀掉后 /rslidar_points 停发，子图帧数冻结，旧实现会永远
        # 打印 stationary_wait=0.0s 且不再做任何 BEVPlace 尝试，从日志上看像节点卡死。
        # 等 verifier 结果时不打断（那条路径有自己的超时兜底，见 verifier_result_timeout_sec）。
        cloud_age_sec = self.cloud_stall_age_sec()
        # cloud_received_once：首帧还没到时不算断流。驱动要 8~10s 才开好 socket，
        # 这段时间本就该等，不该报「无法继续全局重定位」的 ERROR。
        if (
            self.cloud_received_once
            and not self.awaiting_verifier
            and cloud_age_sec > self.cloud_stall_timeout_sec
        ):
            self.cloud_stall_status_count += 1
            if self.cloud_stall_status_count % 5 == 1:
                message = (
                    f"定位点云断流：已 {cloud_age_sec:.1f}s 没有收到新的 {self.pointcloud_topic} 点云"
                    f"（阈值 {self.cloud_stall_timeout_sec:.1f}s），无法继续全局重定位。"
                    "请检查雷达驱动/转轴节点是否还在发布（常见原因：内存不足被 OOM 杀掉），"
                    "以及 odom->lidar TF 是否一直查不到。"
                )
                self.publish_status("cloud_stall " + message)
                if self.cloud_stall_status_count == 1:
                    self.get_logger().error(message)
                else:
                    self.get_logger().warn(message)
            return
        # 运动期子图被糊点云污染，跳过匹配（首次冷启动定位除外，保证启动即尝试）。
        # 方案3（running 纠偏）例外：它的全部意义就是在车走的时候配一次，这里放过它。
        if (
            self.enable_motion_stop_submap_reset
            and not self._is_stopped
            and self.has_localized_once
            and not self._corr_is_running()
            and not self._corr_is_manual()
        ):
            self._skip_moving_log_count += 1
            if self._skip_moving_log_count % 5 == 1:
                self.publish_status("auto_retry skip_moving：运动期子图被糊点云污染，待停止后重定位")
            return
        # 等 verifier 结果期间不重复发查询；超时后重新采样（用最新点云）。
        if self.awaiting_verifier:
            wait_sec = (self.get_clock().now().nanoseconds - self.verifier_wait_started_ns) / 1e9
            if wait_sec < self.verifier_result_timeout_sec:
                return
            self._cancel_prior_attempts()
            if self.awaiting_verdict_seq:
                self._finalize_match_row(
                    self.awaiting_verdict_seq,
                    "verifier_timeout",
                    f"wait={wait_sec:.3f}s timeout={self.verifier_result_timeout_sec:.1f}s",
                )
            self.awaiting_verifier = False
            self.publish_status(
                f"auto_retry attempt={self.attempt_count} verifier_timeout={wait_sec:.1f}s wait_odom_motion"
            )

        # 子图规模闸门：已经定位过之后，碎子图就不发尝试，继续等静止帧攒够。
        # 「停—转—停」的假静止会把子图反复清空，只拿 7~10 帧去检索时 BEVPlace 结果会乱跳
        # （desc 0.23~0.40、内点比 0.08~0.19），验证器必然判不一致，白跑一次 torch 推理。
        # 首次定位例外：冷启动要尽快出车，不等攒帧。
        if self.has_localized_once and not self._corr_is_manual():
            with self._frames_lock:
                attempt_frame_count = len(self.frames)
                span_sec = 0.0
                if attempt_frame_count >= 2:
                    span_sec = (
                        self.frames[-1].stamp.nanoseconds - self.frames[0].stamp.nanoseconds
                    ) / 1e9
            # 保护：缓存里最老帧到最新帧已经超过子图时间窗，说明时间窗已「装不下更多帧」
            # （低频点云，例如雷达被饿到 1~2Hz），再等也到不了门槛。此时放弃门槛，
            # 否则会永远等不到「够帧」而彻底不重定位。
            window_saturated = span_sec >= self.local_submap_duration_sec
            if attempt_frame_count < self.min_attempt_frames and not window_saturated:
                self._waiting_frames_status_count += 1
                if self._waiting_frames_status_count % 5 == 1:
                    self.publish_status(
                        f"auto_retry waiting_submap_size frames={attempt_frame_count}"
                        f"/{self.min_attempt_frames} span={span_sec:.1f}s"
                        "：子图还没攒够，碎子图会让 BEVPlace 位置乱跳"
                    )
                return
        self._waiting_frames_status_count = 0

        attempt_t0 = self.wall_now_sec()
        built = self.build_current_local_bev()
        if built is None:
            return
        query_image, registration_points, odom_t_lidar, stamp = built
        submap_stats = self._submap_stats()

        moved, translation, yaw_deg = self.moved_since_last_attempt(odom_t_lidar)
        # 静止重试计时同时看「墙上时钟」和「点云时钟」，取较大者：
        # 原来只用 stamp 差值，而 RSAIRY 原始点云 stamp 会走慢甚至停滞，点云一断差值恒为 0，
        # stationary_retry_due 永远为假 → 重试静默失效。墙上时钟保证它总能按时触发。
        stationary_wait_cloud_sec = 0.0
        if self.last_attempt_stamp is not None:
            stationary_wait_cloud_sec = max(
                0.0, (stamp.nanoseconds - self.last_attempt_stamp.nanoseconds) / 1e9
            )
        stationary_wait_wall_sec = 0.0
        if self.last_attempt_wall_sec is not None:
            stationary_wait_wall_sec = max(0.0, self.wall_now_sec() - self.last_attempt_wall_sec)
        stationary_wait_sec = max(stationary_wait_cloud_sec, stationary_wait_wall_sec)
        stationary_retry_due = (
            (self.last_attempt_stamp is not None or self.last_attempt_wall_sec is not None)
            and stationary_wait_sec >= self.stationary_retry_period_sec
        )
        if self.correction_active:
            # 纠偏（停靠 / 行进中）：车本来就不动（或本来就在动），「必须移动过 odom」
            # 这条门不适用（否则每次都判「没动」而永远不发尝试）；节奏改由
            # *_correction_retry_period_sec 控制——verifier 一次 small_gicp 要 1~3s，
            # 密集重试只会把队列塞满。
            if self._corr_require_stationary() and not self.correction_saw_stop:
                # 停靠到站现在只看 1m/±10°，可能比车完全停稳更早发「停靠中」；
                # _wakeup() 会把 _is_stopped 预置成 True，不能只信它。要求连续
                # motion_stop_confirm_frames 个真实静止帧确认过再发 attempt。
                self.publish_status(f"{self._corr_label()} waiting_stop：等车停稳再检索")
                return
            attempt_due = (
                self.last_attempt_wall_sec is None
                or stationary_wait_wall_sec >= self._corr_retry_period_sec()
            )
            if not attempt_due:
                return
            if self.correction_attempts >= self._corr_max_attempts():
                self._end_correction("max_attempts")
                return
        elif self.auto_retry_until_localized and not moved and not stationary_retry_due:
            self.waiting_motion_status_count += 1
            # 限制等待日志频率；点云仍持续更新，达到门槛时立即使用最新帧。
            if self.waiting_motion_status_count % 5 == 1:
                self.publish_status(
                    f"auto_retry waiting_odom_motion translation={translation:.3f}m "
                    f"yaw={yaw_deg:.2f}deg stationary_wait={stationary_wait_sec:.1f}s "
                    f"(wall={stationary_wait_wall_sec:.1f}s/cloud={stationary_wait_cloud_sec:.1f}s) "
                    f"cloud_age={cloud_age_sec:.1f}s latest_stamp={stamp.nanoseconds}"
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
        self.last_attempt_wall_sec = self.wall_now_sec()
        self.attempt_count += 1
        if self.correction_active:
            self.correction_attempts += 1
        attempt_label = self._corr_label() if self.correction_active else "auto_retry"
        # 在 attempt 起点锁存模式：检索期间即使停靠纠偏抢占了 running，
        # 这一轮的候选也仍然按 running 标记，不能被停靠纠偏认领。
        attempt_started_ns = self.get_clock().now().nanoseconds
        attempt_mode = self.correction_mode if self.correction_active else "auto_retry"
        attempt_deadline_ns = int(self.correction_deadline_wall_sec * 1e9)
        # 锁存本轮纠偏序号：检索/推理要几秒，期间如果用户又点了一次 /initialpose
        # （或停靠纠偏抢占了 running），这一轮的圆心/模式已经作废，结果必须丢弃。
        attempt_correction_count = self.correction_count if self.correction_active else -1
        # frame_age = 这次尝试用的子图「内容有多旧」；exact/fallback = 这份 odom 是按
        # 该帧自己的 stamp 精确查到的、还是回退到「最新 TF」凑的。这两个数就是
        # 「BEVPlace 拿到的 odom 是不是这一帧对应的时刻」的直接证据。
        with self._frames_lock:
            frame_count = len(self.frames)
            newest_arrival = self.frames[-1].arrival_wall_sec if self.frames else 0.0
        self.publish_status(
            f"{attempt_label} attempt={self.attempt_count} use_latest_cloud stamp={stamp.nanoseconds} "
            f"frames={frame_count} frame_age={self.wall_now_sec() - newest_arrival:.2f}s "
            f"odom_tf_exact/fallback={self.exact_tf_lookup_count}/{self.latest_tf_fallback_count} "
            f"odom_tf_deferred/dropped={self.odom_tf_deferred_count}/{self.odom_tf_dropped_count} "
            # feat_cache=命中/未命中：未命中就意味着这一轮多跑了一次 CUDA 前向（0.09s）。
            f"feat_cache={self.local_feat_cache_hits}/{self.local_feat_cache_misses}"
            + (
                f" correction={self.correction_attempts}/{self._corr_max_attempts()}"
                if self.correction_active
                else ""
            )
        )
        descriptor, query_local_feat = self.infer_features(query_image)
        search_mode, retrieval = self.select_retrieval(
            descriptor, odom_t_lidar, correction_mode=self.correction_active
        )
        search_info = getattr(self, "_last_search_info", {}) or {}
        retrieval_count = len(retrieval)
        candidates, fallback_count, candidate_debug = self.score_retrieval(
            query_image, query_local_feat, odom_t_lidar, retrieval, stage=search_mode
        )
        # 兜底全局搜索也要按模式分开：纠偏（停靠/行进中）默认不许回退全局（一旦回退
        # 就可能跳到相似的另一条走廊），常规重定位仍按 local_search_fallback_to_global。
        fallback_allowed = (
            self._corr_fallback_to_global()
            if self.correction_active
            else self.local_search_fallback_to_global
        )
        fallback_used = False
        if not candidates and search_mode == "local" and fallback_allowed:
            self.publish_status("odom_local_search 附近关键帧无通过候选，回退全局搜索重试。")
            fallback_used = True
            candidates, fallback_count, fallback_debug = self.score_retrieval(
                query_image, query_local_feat, odom_t_lidar, self.top_k(descriptor),
                stage="global_fallback",
            )
            candidate_debug.extend(fallback_debug)
        # 退化走廊里 RANSAC 内点数是噪声，错误的同走廊邻居能拿到更多内点、把正确帧压到后面；
        # 改为描述子距离优先(低距离=更像正确地点)，内点只作并列时的次级排序。
        candidates.sort(key=lambda item: (item.descriptor_distance, -item.ransac_inliers))
        # 局部搜索时预留一半 GICP 名额给圆心附近空间最近的关键帧，避免描述子排序把
        # 真正近邻挤出 top-8（2026-12-16 停靠点 #4/#5 就是近邻完全没进候选）。
        nearest_candidates, nearest_debug = self._build_nearest_keyframe_candidates(
            descriptor, query_image, query_local_feat, odom_t_lidar, search_info
        )
        if nearest_debug:
            candidate_debug.extend(nearest_debug)
            self.publish_status(
                f"nearest_keyframe_quota selected={len(nearest_candidates)} "
                f"ids={[int(candidate.entry.keyframe_id) for candidate in nearest_candidates]}"
            )
        if nearest_candidates:
            candidates = self._merge_candidates_with_quota(candidates, nearest_candidates)
        node_elapsed_sec = self.wall_now_sec() - attempt_t0
        if not candidates:
            match_row = self._new_match_row(
                attempt_mode, attempt_label, self.attempt_count, submap_stats,
                int(registration_points.shape[0]), int(np.count_nonzero(query_image)),
                node_elapsed_sec, search_info, retrieval_count, fallback_used,
                fallback_count, candidate_debug, candidates,
            )
            match_row["verifier_result"] = "no_candidates"
            match_row["verdict_detail"] = (
                f"search_mode={search_mode} retrieval={retrieval_count} "
                f"fallback_used={fallback_used}"
            )
            self._write_match_row(match_row)
            self.publish_status(
                f"BEVPlace++匹配失败：第 {self.attempt_count} 次没有满足距离门限的描述子候选，"
                "等待 odom 运动或静止重试周期后使用最新点云重试。"
            )
            return
        match_row = self._new_match_row(
            attempt_mode, attempt_label, self.attempt_count, submap_stats,
            int(registration_points.shape[0]), int(np.count_nonzero(query_image)),
            node_elapsed_sec, search_info, retrieval_count, fallback_used,
            fallback_count, candidate_debug, candidates,
        )
        current_mode_after = self.correction_mode if self.correction_active else "auto_retry"
        current_count_after = self.correction_count if self.correction_active else -1
        if (
            attempt_mode != current_mode_after
            or attempt_correction_count != current_count_after
        ):
            match_row["verifier_result"] = "discard_attempt"
            match_row["verdict_detail"] = (
                f"mode_changed {attempt_mode}#{attempt_correction_count}->"
                f"{current_mode_after}#{current_count_after}"
            )
            self._write_match_row(match_row)
            self.publish_status(
                f"discard_attempt mode_changed {attempt_mode}#{attempt_correction_count}→"
                f"{current_mode_after}#{current_count_after}：本轮候选基于旧圆心/旧任务，"
                "不提交验证，等待新任务下一轮检索"
            )
            return
        anchor_before = self._lookup_map_t_odom_matrix()
        if anchor_before is not None:
            match_row["anchor_before_x"] = round(float(anchor_before[0, 3]), 3)
            match_row["anchor_before_y"] = round(float(anchor_before[1, 3]), 3)
            match_row["anchor_before_yaw_deg"] = round(
                math.degrees(yaw_from_transform(anchor_before)), 3
            )
        self.publish_source_cloud(registration_points, stamp)
        seq = self.publish_candidates(
            candidates, stamp, attempt_mode, attempt_started_ns, attempt_deadline_ns)
        match_row["attempt_seq"] = int(seq)
        with self.match_log_lock:
            self._pending_match_rows[int(seq)] = {
                "row": match_row,
                "published_wall_sec": self.wall_now_sec(),
                "anchor_before_matrix": anchor_before,
                "odom_t_lidar": odom_t_lidar,
            }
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

    def publish_candidates(
        self, candidates: Sequence[CandidateResult], stamp: Time, attempt_mode: str,
        attempt_started_ns: int, attempt_deadline_ns: int,
    ) -> int:
        selected = list(candidates[: self.top_k_candidates])
        # PoseArray 本身不携带关键帧 ID；用同一时间戳发布 ID 数组，供 verifier
        # 精确加载 manifest 中对应的 keyframes/*.pcd，避免按位置猜测关键帧。
        # data[1] 位置放一个负数哨兵 -(该次尝试序号+1)：验证器把它当「这是第几次尝试」，
        # 原样回显在 accept/reject 里，本节点据此判断回执是否还属于它在等的那一次。
        # 负数在验证器的 ID 解析里本来就被跳过，所以老验证器也能正常读（只是不带序号）。
        self.verdict_seq += 1
        seq = self.verdict_seq
        self._attempt_modes[seq] = attempt_mode
        # 只把「属于当前模式」的 attempt 设为等待项：
        #   - 停靠纠偏启动后，之前 running 的 attempt 即使晚发布，也不能覆盖停靠的等待序号；
        #   - 它的回执会因 seq/mode 不匹配被忽略，停靠纠偏继续走自己的 full 尝试。
        current_mode = self.correction_mode if self.correction_active else "auto_retry"
        if attempt_mode == current_mode:
            self.awaiting_verdict_seq = seq
        # running_correction_mode == yaw_only 时，本轮（且只有本轮）额外带一个哨兵，
        # 让验证器只落地旋转、绕机器人当前位置转，平移等停靠点静止后再说。
        # 用 attempt 起点锁存的 attempt_mode，而不是可能已被停靠抢占的 self.correction_mode。
        yaw_only = (
            attempt_mode == "running"
            and self.running_correction_mode == "yaw_only"
        )
        # See prior_attempt.hpp. Use ROS time on both ends, including bag replay.
        metadata = []
        if self.prior_mode != "legacy":
            deadline = self.get_clock().now().nanoseconds + int(self.verifier_result_timeout_sec * 1e9)
            if attempt_mode != "auto_retry":
                deadline = min(deadline, attempt_deadline_ns)
            # One /initialpose has one deadline across all of its retries.
            manual_session = attempt_deadline_ns if attempt_mode == "manual" else 0
            metadata = [-1_000_000_002, attempt_started_ns, deadline, manual_session]
        ids_msg = Int64MultiArray()
        ids_msg.data = (
            [int(stamp.nanoseconds)] + metadata + [-(seq + 1)]
            + ([self._YAW_ONLY_SENTINEL] if yaw_only else [])
            + [int(candidate.entry.keyframe_id) for candidate in selected]
        )
        self.candidate_ids_pub.publish(ids_msg)

        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp.to_msg()
        msg.poses = [pose_msg_from_transform(candidate.map_t_lidar) for candidate in selected]
        self.candidates_pub.publish(msg)
        return seq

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
    executor = None
    try:
        node = BevplaceRelocalizationNode()
        # 用多线程执行器 + tf2 自带的 ReentrantCallbackGroup：
        # 一次尝试要跑 torch 推理 + RANSAC，实测能把回调队列压住十几秒；单线程 spin 时
        # /tf 订阅会跟着饿死，TF 缓冲里「最新」的 odom 就是十几秒前的那个，于是每帧点云
        # 配到的 odom 都是过时的（这正是现场看到的「odom 明明准确，BEVPlace 却用了过时
        # odom」）。多线程后 /tf 在另一个线程持续进缓冲，本节点其余回调仍在同一个互斥组里
        # 串行执行（frames 队列等状态不会被并发修改）。
        threads = int(node.get_parameter("executor_threads").value)
        if threads <= 1:
            # 逃生门：executor_threads:=1 回到单线程 spin（旧行为，TF 会被 torch 卡住饿死）。
            rclpy.spin(node)
        else:
            executor = MultiThreadedExecutor(num_threads=max(2, threads))
            executor.add_node(node)
            executor.spin()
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
        if executor is not None:
            executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
