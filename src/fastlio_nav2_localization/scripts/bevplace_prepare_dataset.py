#!/usr/bin/env python3
"""把 FAST-LIO 历史 session 转成 BEVPlace++ 可用的 BEV 图片数据集。"""

from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

import cv2
import numpy as np


@dataclass
class PoseRecord:
    keyframe_id: int
    stamp: float
    pcd_path: str
    translation: np.ndarray
    quaternion_xyzw: np.ndarray


@dataclass
class VariantConfig:
    name: str
    remove_ceiling: bool
    remove_ground_thin_layer: bool


VARIANTS = (
    VariantConfig("A_all", remove_ceiling=False, remove_ground_thin_layer=False),
    VariantConfig("B_no_ceiling", remove_ceiling=True, remove_ground_thin_layer=False),
    VariantConfig("C_no_ground_no_ceiling", remove_ceiling=True, remove_ground_thin_layer=True),
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="为 BEVPlace++ 可行性测试生成 keyframe BEV 图片和 pose manifest。"
    )
    parser.add_argument(
        "--session-dir",
        type=Path,
        default=Path("mapping_sessions/2026-06-12_15-29-00"),
        help="包含 poses_optimized.txt 和 keyframes/*.pcd 的历史建图 session。",
    )
    parser.add_argument("--poses-file", default="poses_optimized.txt", help="session 内的优化后位姿文件。")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="输出目录；默认写到 <session-dir>/bevplace_prepared。",
    )
    parser.add_argument("--stride", type=int, default=1, help="每隔多少个 keyframe 导出一次。")
    parser.add_argument("--max-keyframes", type=int, default=0, help="最多导出多少帧；0 表示不限制。")
    parser.add_argument(
        "--accumulate-neighbor-keyframes",
        type=int,
        default=0,
        help="每个 anchor 前后各累计多少个邻近 keyframe 生成局部 submap；0 表示只用单个 keyframe。",
    )
    parser.add_argument("--range-m", type=float, default=40.0, help="BEV 正方形范围半径，默认和官方脚本一致。")
    parser.add_argument("--resolution-m", type=float, default=0.4, help="BEV 栅格分辨率，默认和官方脚本一致。")
    parser.add_argument("--ceiling-z-m", type=float, default=1.8, help="B/C 方案裁掉高于该 z 的天花板点。")
    parser.add_argument(
        "--ground-z-min-m",
        type=float,
        default=-0.45,
        help="C 方案地面薄层下界，坐标系为 ROS X前/Y左/Z上的 LiDAR 局部系。",
    )
    parser.add_argument(
        "--ground-z-max-m",
        type=float,
        default=0.10,
        help="C 方案地面薄层上界，坐标系为 ROS X前/Y左/Z上的 LiDAR 局部系。",
    )
    parser.add_argument("--min-points", type=int, default=50, help="过滤后少于该点数时仍写空图，但在 manifest 中标记。")
    parser.add_argument("--source-forward-axis", choices=("x", "y", "z"), default="z")
    parser.add_argument("--source-left-axis", choices=("x", "y", "z"), default="x")
    parser.add_argument("--source-up-axis", choices=("x", "y", "z"), default="y")
    parser.add_argument("--source-forward-sign", type=float, default=-1.0)
    parser.add_argument("--source-left-sign", type=float, default=-1.0)
    parser.add_argument("--source-up-sign", type=float, default=1.0)
    return parser.parse_args()


def axis_index(axis: str) -> int:
    return {"x": 0, "y": 1, "z": 2}[axis]


def axis_sign(sign: float) -> float:
    return 1.0 if sign >= 0.0 else -1.0


def make_axis_remap(args: argparse.Namespace) -> np.ndarray:
    remap = np.zeros((3, 3), dtype=np.float64)
    remap[0, axis_index(args.source_forward_axis)] = axis_sign(args.source_forward_sign)
    remap[1, axis_index(args.source_left_axis)] = axis_sign(args.source_left_sign)
    remap[2, axis_index(args.source_up_axis)] = axis_sign(args.source_up_sign)
    if abs(float(np.linalg.det(remap))) < 0.5:
        raise ValueError("source axes must use x/y/z exactly once")
    return remap


def read_poses(session_dir: Path, poses_file: str) -> List[PoseRecord]:
    poses_path = session_dir / poses_file
    records: List[PoseRecord] = []
    with poses_path.open("r", encoding="utf-8") as f:
        for line_number, line in enumerate(f, start=1):
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 10:
                raise ValueError(f"{poses_path}:{line_number} pose row has fewer than 10 fields")
            records.append(
                PoseRecord(
                    keyframe_id=int(parts[0]),
                    stamp=float(parts[1]),
                    pcd_path=parts[2],
                    translation=np.array([float(parts[3]), float(parts[4]), float(parts[5])], dtype=np.float64),
                    quaternion_xyzw=np.array(
                        [float(parts[6]), float(parts[7]), float(parts[8]), float(parts[9])],
                        dtype=np.float64,
                    ),
                )
            )
    return records


def quaternion_to_matrix(q_xyzw: np.ndarray) -> np.ndarray:
    q = q_xyzw.astype(np.float64)
    norm = np.linalg.norm(q)
    if norm <= 0.0:
        raise ValueError("zero quaternion")
    x, y, z, w = q / norm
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
    else:
        diag = np.diag(m)
        if diag[0] > diag[1] and diag[0] > diag[2]:
            s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
            qw = (m[2, 1] - m[1, 2]) / s
            qx = 0.25 * s
            qy = (m[0, 1] + m[1, 0]) / s
            qz = (m[0, 2] + m[2, 0]) / s
        elif diag[1] > diag[2]:
            s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
            qw = (m[0, 2] - m[2, 0]) / s
            qx = (m[0, 1] + m[1, 0]) / s
            qy = 0.25 * s
            qz = (m[1, 2] + m[2, 1]) / s
        else:
            s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
            qw = (m[1, 0] - m[0, 1]) / s
            qx = (m[0, 2] + m[2, 0]) / s
            qy = (m[1, 2] + m[2, 1]) / s
            qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    return q / np.linalg.norm(q)


def remap_pose(record: PoseRecord, remap: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    source_rotation = quaternion_to_matrix(record.quaternion_xyzw)
    ros_rotation = remap @ source_rotation @ remap.T
    ros_translation = remap @ record.translation
    ros_quaternion = matrix_to_quaternion_xyzw(ros_rotation)
    return ros_translation, ros_quaternion, ros_rotation


def transform_local_to_map(points: np.ndarray, rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    return points @ rotation.T + translation.reshape(1, 3)


def transform_map_to_local(points: np.ndarray, rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    return (points - translation.reshape(1, 3)) @ rotation


def pcd_dtype(type_name: str, size: int) -> str:
    if type_name == "F":
        return {4: "<f4", 8: "<f8"}[size]
    if type_name == "I":
        return {1: "<i1", 2: "<i2", 4: "<i4", 8: "<i8"}[size]
    if type_name == "U":
        return {1: "<u1", 2: "<u2", 4: "<u4", 8: "<u8"}[size]
    raise ValueError(f"unsupported PCD TYPE {type_name}")


def read_pcd_xyz(path: Path) -> np.ndarray:
    with path.open("rb") as f:
        header: Dict[str, List[str]] = {}
        data_kind = None
        while True:
            raw_line = f.readline()
            if not raw_line:
                raise ValueError(f"{path} missing DATA header")
            line = raw_line.decode("utf-8", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            if key == "DATA":
                data_kind = parts[1].lower()
                break
            header[key] = parts[1:]

        fields = header.get("FIELDS")
        sizes = [int(v) for v in header.get("SIZE", [])]
        types = header.get("TYPE")
        counts = [int(v) for v in header.get("COUNT", ["1"] * len(fields or []))]
        points = int(header.get("POINTS", header.get("WIDTH", ["0"]))[0])
        if not fields or not sizes or not types or not points:
            raise ValueError(f"{path} has incomplete PCD header")
        if "x" not in fields or "y" not in fields or "z" not in fields:
            raise ValueError(f"{path} does not contain x/y/z fields")

        if data_kind == "binary":
            dtype_fields = []
            for name, size, type_name, count in zip(fields, sizes, types, counts):
                dtype = np.dtype(pcd_dtype(type_name, size))
                if count == 1:
                    dtype_fields.append((name, dtype))
                else:
                    dtype_fields.append((name, dtype, (count,)))
            dtype = np.dtype(dtype_fields)
            data = f.read(points * dtype.itemsize)
            cloud = np.frombuffer(data, dtype=dtype, count=points)
            return np.column_stack((cloud["x"], cloud["y"], cloud["z"])).astype(np.float32, copy=False)

        if data_kind == "ascii":
            data = np.loadtxt(f, dtype=np.float32, ndmin=2)
            x_index = fields.index("x")
            y_index = fields.index("y")
            z_index = fields.index("z")
            return data[:, [x_index, y_index, z_index]]

        raise ValueError(f"{path} uses unsupported DATA {data_kind}")


def filter_variant(points: np.ndarray, variant: VariantConfig, args: argparse.Namespace) -> np.ndarray:
    if points.size == 0:
        return points
    mask = np.isfinite(points).all(axis=1)
    if variant.remove_ceiling:
        mask &= points[:, 2] <= args.ceiling_z_m
    if variant.remove_ground_thin_layer:
        ground = (points[:, 2] >= args.ground_z_min_m) & (points[:, 2] <= args.ground_z_max_m)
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


def write_kitti_pose_row(rotation: np.ndarray, translation: np.ndarray) -> str:
    pose = np.hstack((rotation, translation.reshape(3, 1)))
    return " ".join(f"{value:.9f}" for value in pose.reshape(-1))


def ensure_dirs(output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    for variant in VARIANTS:
        (output_dir / variant.name / "bev_imgs").mkdir(parents=True, exist_ok=True)


def iter_selected(records: List[PoseRecord], stride: int, max_keyframes: int) -> Iterable[PoseRecord]:
    selected = records[::stride]
    if max_keyframes > 0:
        selected = selected[:max_keyframes]
    return selected


def build_anchor_points(
    session_dir: Path,
    records: Sequence[PoseRecord],
    anchor_index: int,
    remap: np.ndarray,
    ros_pose_cache: Dict[int, Tuple[np.ndarray, np.ndarray, np.ndarray]],
    accumulate_neighbor_keyframes: int,
) -> np.ndarray:
    anchor_record = records[anchor_index]
    if accumulate_neighbor_keyframes <= 0:
        source_points = read_pcd_xyz(session_dir / anchor_record.pcd_path)
        return (remap @ source_points.T).T.astype(np.float32, copy=False)

    anchor_translation, _, anchor_rotation = ros_pose_cache[anchor_record.keyframe_id]
    begin = max(0, anchor_index - accumulate_neighbor_keyframes)
    end = min(len(records), anchor_index + accumulate_neighbor_keyframes + 1)
    local_clouds = []
    for neighbor in records[begin:end]:
        source_points = read_pcd_xyz(session_dir / neighbor.pcd_path)
        neighbor_local = (remap @ source_points.T).T.astype(np.float32, copy=False)
        neighbor_translation, _, neighbor_rotation = ros_pose_cache[neighbor.keyframe_id]
        map_points = transform_local_to_map(neighbor_local, neighbor_rotation, neighbor_translation)
        anchor_local = transform_map_to_local(map_points, anchor_rotation, anchor_translation)
        local_clouds.append(anchor_local.astype(np.float32, copy=False))
    return np.concatenate(local_clouds, axis=0) if local_clouds else np.zeros((0, 3), dtype=np.float32)


def main() -> None:
    args = parse_args()
    if args.stride <= 0:
        raise ValueError("--stride must be positive")
    if args.accumulate_neighbor_keyframes < 0:
        raise ValueError("--accumulate-neighbor-keyframes must be non-negative")
    if args.resolution_m <= 0.0 or args.range_m <= 0.0:
        raise ValueError("--resolution-m and --range-m must be positive")
    if args.ground_z_max_m <= args.ground_z_min_m:
        raise ValueError("--ground-z-max-m must be larger than --ground-z-min-m")

    session_dir = args.session_dir.resolve()
    output_dir = args.output_dir.resolve() if args.output_dir else session_dir / "bevplace_prepared"
    remap = make_axis_remap(args)
    records = read_poses(session_dir, args.poses_file)
    selected_records = list(iter_selected(records, args.stride, args.max_keyframes))
    ensure_dirs(output_dir)
    ros_pose_cache = {
        record.keyframe_id: remap_pose(record, remap)
        for record in selected_records
    }

    top_manifest_rows = []
    variant_rows: Dict[str, List[Dict[str, object]]] = {variant.name: [] for variant in VARIANTS}
    pose_rows: List[str] = []
    variant_pose_rows: Dict[str, List[str]] = {variant.name: [] for variant in VARIANTS}
    variant_counts = {
        variant.name: {
            "images": 0,
            "sparse_images": 0,
            "total_points_after_filter": 0,
            "total_nonzero_pixels": 0,
        }
        for variant in VARIANTS
    }

    for selected_index, record in enumerate(selected_records):
        # 历史 keyframe cloud 是 FAST-LIO 原始轴，这里统一成 ROS/Nav2 的 X前/Y左/Z上。
        ros_points = build_anchor_points(
            session_dir,
            selected_records,
            selected_index,
            remap,
            ros_pose_cache,
            args.accumulate_neighbor_keyframes,
        )
        ros_translation, ros_quaternion, ros_rotation = ros_pose_cache[record.keyframe_id]
        image_name = f"{record.keyframe_id:06d}.png"
        pose_row = write_kitti_pose_row(ros_rotation, ros_translation)
        pose_rows.append(pose_row)

        base_row = {
            "id": record.keyframe_id,
            "stamp": f"{record.stamp:.9f}",
            "pcd_path": record.pcd_path,
            "image_name": image_name,
            "source_x": f"{record.translation[0]:.9f}",
            "source_y": f"{record.translation[1]:.9f}",
            "source_z": f"{record.translation[2]:.9f}",
            "ros_x": f"{ros_translation[0]:.9f}",
            "ros_y": f"{ros_translation[1]:.9f}",
            "ros_z": f"{ros_translation[2]:.9f}",
            "ros_qx": f"{ros_quaternion[0]:.9f}",
            "ros_qy": f"{ros_quaternion[1]:.9f}",
            "ros_qz": f"{ros_quaternion[2]:.9f}",
            "ros_qw": f"{ros_quaternion[3]:.9f}",
            "raw_points": int(ros_points.shape[0]),
            "accumulate_neighbor_keyframes": int(args.accumulate_neighbor_keyframes),
        }
        top_manifest_rows.append(base_row)

        for variant in VARIANTS:
            variant_points = filter_variant(ros_points, variant, args)
            image = bev_image(variant_points, args.range_m, args.resolution_m)
            out_path = output_dir / variant.name / "bev_imgs" / image_name
            cv2.imwrite(str(out_path), image)
            nonzero_pixels = int(np.count_nonzero(image))
            sparse = int(variant_points.shape[0] < args.min_points)
            variant_row = {
                **base_row,
                "variant": variant.name,
                "points_after_filter": int(variant_points.shape[0]),
                "nonzero_pixels": nonzero_pixels,
                "sparse": sparse,
                "image_path": str(out_path.relative_to(output_dir)),
            }
            variant_rows[variant.name].append(variant_row)
            variant_pose_rows[variant.name].append(pose_row)
            variant_counts[variant.name]["images"] += 1
            variant_counts[variant.name]["sparse_images"] += sparse
            variant_counts[variant.name]["total_points_after_filter"] += int(variant_points.shape[0])
            variant_counts[variant.name]["total_nonzero_pixels"] += nonzero_pixels

    top_fields = list(top_manifest_rows[0].keys()) if top_manifest_rows else []
    with (output_dir / "manifest.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=top_fields)
        writer.writeheader()
        writer.writerows(top_manifest_rows)

    with (output_dir / "poses_kitti.txt").open("w", encoding="utf-8") as f:
        f.write("\n".join(pose_rows) + ("\n" if pose_rows else ""))

    for variant in VARIANTS:
        variant_dir = output_dir / variant.name
        fields = list(variant_rows[variant.name][0].keys()) if variant_rows[variant.name] else []
        with (variant_dir / "manifest.csv").open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(variant_rows[variant.name])
        with (variant_dir / "poses_kitti.txt").open("w", encoding="utf-8") as f:
            rows = variant_pose_rows[variant.name]
            f.write("\n".join(rows) + ("\n" if rows else ""))

    summary = {
        "session_dir": str(session_dir),
        "poses_file": args.poses_file,
        "output_dir": str(output_dir),
        "keyframes_in_poses": len(records),
        "keyframes_exported": len(selected_records),
        "axis_remap": remap.tolist(),
        "range_m": args.range_m,
        "resolution_m": args.resolution_m,
        "image_size": int(math.floor((2.0 * args.range_m) / args.resolution_m)) + 1,
        "ceiling_z_m": args.ceiling_z_m,
        "ground_z_min_m": args.ground_z_min_m,
        "ground_z_max_m": args.ground_z_max_m,
        "accumulate_neighbor_keyframes": args.accumulate_neighbor_keyframes,
        "variants": variant_counts,
    }
    with (output_dir / "summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
