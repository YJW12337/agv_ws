#!/usr/bin/env python3
"""对已提取的 BEVPlace++ descriptor 做 top-K 检索可行性评估。"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="根据 manifest 和 descriptor 评估 BEVPlace++ top-K 召回。")
    parser.add_argument("--manifest", type=Path, required=True, help="database 的 variant manifest.csv；单 session 自检时也用它。")
    parser.add_argument(
        "--descriptors",
        type=Path,
        required=True,
        help="database 的 .npy/.npz descriptor 文件；.npz 推荐包含 ids 和 descriptors。",
    )
    parser.add_argument("--query-manifest", type=Path, default=None, help="另一段 query 轨迹的 variant manifest.csv。")
    parser.add_argument("--query-descriptors", type=Path, default=None, help="另一段 query 轨迹的 .npy/.npz descriptor 文件。")
    parser.add_argument("--output-dir", type=Path, default=None, help="默认写到 descriptor 文件同目录。")
    parser.add_argument("--split", choices=("even_odd", "first_second", "all_cross"), default="even_odd")
    parser.add_argument("--database-ids", type=Path, default=None, help="可选：每行一个 database keyframe id。")
    parser.add_argument("--query-ids", type=Path, default=None, help="可选：每行一个 query keyframe id。")
    parser.add_argument("--positive-radius-m", type=float, default=3.0, help="xy 距离小于该值视为 top-K 正样本。")
    parser.add_argument("--top-k", type=int, nargs="+", default=[1, 5, 10, 20])
    parser.add_argument("--chunk-size", type=int, default=128)
    return parser.parse_args()


def read_manifest(path: Path) -> List[dict]:
    with path.open("r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise RuntimeError(f"empty manifest: {path}")
    return rows


def read_id_file(path: Path) -> List[int]:
    ids = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#"):
                ids.append(int(line))
    return ids


def load_descriptors(path: Path) -> Tuple[np.ndarray, np.ndarray | None]:
    if path.suffix == ".npy":
        return np.load(path).astype(np.float32), None
    if path.suffix == ".npz":
        data = np.load(path)
        key = "descriptors" if "descriptors" in data.files else data.files[0]
        descriptors = data[key].astype(np.float32)
        ids = data["ids"].astype(np.int32) if "ids" in data.files else None
        return descriptors, ids
    raise RuntimeError(f"unsupported descriptor file: {path}")


def normalize_rows(values: np.ndarray) -> np.ndarray:
    norms = np.linalg.norm(values, axis=1, keepdims=True)
    norms[norms <= 1e-12] = 1.0
    return values / norms


def rows_by_id(rows: Sequence[dict]) -> Dict[int, dict]:
    return {int(row["id"]): row for row in rows}


def descriptor_table(rows: Sequence[dict], descriptors: np.ndarray, descriptor_ids: np.ndarray | None) -> Dict[int, np.ndarray]:
    if descriptor_ids is None:
        if len(rows) != descriptors.shape[0]:
            raise RuntimeError(
                "descriptor 行数和 manifest 行数不同，且 .npz 中没有 ids；无法可靠对齐。"
            )
        return {int(row["id"]): descriptors[index] for index, row in enumerate(rows)}
    if descriptor_ids.shape[0] != descriptors.shape[0]:
        raise RuntimeError("ids 和 descriptors 行数不同")
    return {int(descriptor_ids[index]): descriptors[index] for index in range(descriptors.shape[0])}


def default_split(ids: Sequence[int], split: str) -> Tuple[List[int], List[int]]:
    ordered = sorted(ids)
    if split == "even_odd":
        database = [keyframe_id for keyframe_id in ordered if keyframe_id % 2 == 0]
        query = [keyframe_id for keyframe_id in ordered if keyframe_id % 2 == 1]
        return database, query
    if split == "first_second":
        mid = len(ordered) // 2
        return ordered[:mid], ordered[mid:]
    return ordered, ordered


def pose_xyz(row: dict) -> np.ndarray:
    return np.array([float(row["ros_x"]), float(row["ros_y"]), float(row["ros_z"])], dtype=np.float64)


def evaluate(
    db_rows: Sequence[dict],
    db_descriptors_by_id: Dict[int, np.ndarray],
    query_rows: Sequence[dict],
    query_descriptors_by_id: Dict[int, np.ndarray],
    database_ids: Sequence[int],
    query_ids: Sequence[int],
    positive_radius_m: float,
    top_ks: Sequence[int],
    chunk_size: int,
    exclude_same_numeric_id: bool,
) -> Tuple[dict, List[dict]]:
    db_row_lookup = rows_by_id(db_rows)
    query_row_lookup = rows_by_id(query_rows)
    db_ids = [
        keyframe_id
        for keyframe_id in database_ids
        if keyframe_id in db_descriptors_by_id and keyframe_id in db_row_lookup
    ]
    q_ids = [
        keyframe_id
        for keyframe_id in query_ids
        if keyframe_id in query_descriptors_by_id and keyframe_id in query_row_lookup
    ]
    if not db_ids or not q_ids:
        raise RuntimeError("database/query 为空，请检查 split 或 id 文件。")
    db_index_by_id = {keyframe_id: index for index, keyframe_id in enumerate(db_ids)}

    db_desc = normalize_rows(np.stack([db_descriptors_by_id[keyframe_id] for keyframe_id in db_ids], axis=0))
    q_desc = normalize_rows(np.stack([query_descriptors_by_id[keyframe_id] for keyframe_id in q_ids], axis=0))
    db_xyz = np.stack([pose_xyz(db_row_lookup[keyframe_id]) for keyframe_id in db_ids], axis=0)
    max_k = max(top_ks)
    recalls = {int(k): 0 for k in top_ks}
    eligible_queries = 0
    topk_rows: List[dict] = []

    for begin in range(0, len(q_ids), chunk_size):
        end = min(begin + chunk_size, len(q_ids))
        chunk = q_desc[begin:end]
        # 用矩阵乘法恒等式 ||a-b||^2 = ||a||^2 + ||b||^2 - 2·a·b，避免 materialize
        # (chunk x db x dim) 的巨型中间张量：8192 维 × 2398 帧会 OOM (峰值 ~18.7 GiB)。
        distances = (
            np.sum(chunk ** 2, axis=1, keepdims=True)
            + np.sum(db_desc ** 2, axis=1)[None, :]
            - 2.0 * (chunk @ db_desc.T)
        )
        for local_index, query_id in enumerate(q_ids[begin:end]):
            self_db_index = db_index_by_id.get(query_id) if exclude_same_numeric_id else None
            if self_db_index is not None:
                distances[local_index, self_db_index] = np.inf
            query_xyz = pose_xyz(query_row_lookup[query_id])
            pose_deltas = db_xyz - query_xyz.reshape(1, 3)
            pose_xy_distances = np.linalg.norm(pose_deltas[:, :2], axis=1)
            positives = pose_xy_distances <= positive_radius_m
            if self_db_index is not None:
                positives[self_db_index] = False
            if not np.any(positives):
                continue
            eligible_queries += 1
            candidate_order = np.argsort(distances[local_index])[:max_k]
            for k in top_ks:
                if np.any(positives[candidate_order[:k]]):
                    recalls[int(k)] += 1
            for rank, db_index in enumerate(candidate_order, start=1):
                db_id = db_ids[int(db_index)]
                db_row = db_row_lookup[db_id]
                query_row = query_row_lookup[query_id]
                topk_rows.append(
                    {
                        "query_id": query_id,
                        "rank": rank,
                        "db_id": db_id,
                        "descriptor_distance": f"{float(distances[local_index, db_index]):.9f}",
                        "pose_xy_distance_m": f"{float(pose_xy_distances[db_index]):.9f}",
                        "pose_z_distance_m": f"{float(abs(pose_deltas[db_index, 2])):.9f}",
                        "is_positive": int(positives[db_index]),
                        "query_pcd_path": query_row["pcd_path"],
                        "db_pcd_path": db_row["pcd_path"],
                        "query_image_name": query_row.get("image_name", ""),
                        "db_image_name": db_row.get("image_name", ""),
                    }
                )

    if eligible_queries > 0:
        recall_values = {f"recall_at_{k}": recalls[int(k)] / eligible_queries for k in top_ks}
    else:
        recall_values = {f"recall_at_{k}": 0.0 for k in top_ks}

    summary = {
        "database_size": len(db_ids),
        "query_size": len(q_ids),
        "eligible_queries": eligible_queries,
        "positive_radius_m": positive_radius_m,
        **recall_values,
    }
    return summary, topk_rows


def write_topk(path: Path, rows: Iterable[dict]) -> None:
    rows = list(rows)
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    args = parse_args()
    if args.positive_radius_m <= 0.0:
        raise ValueError("--positive-radius-m must be positive")
    if args.chunk_size <= 0:
        raise ValueError("--chunk-size must be positive")

    db_rows = read_manifest(args.manifest)
    db_descriptors, db_descriptor_ids = load_descriptors(args.descriptors)
    db_descriptors_by_id = descriptor_table(db_rows, db_descriptors, db_descriptor_ids)
    db_available_ids = [int(row["id"]) for row in db_rows if int(row["id"]) in db_descriptors_by_id]

    if bool(args.query_manifest) != bool(args.query_descriptors):
        raise RuntimeError("--query-manifest 和 --query-descriptors 需要同时提供")
    separate_query = args.query_manifest is not None and args.query_descriptors is not None
    if separate_query:
        query_rows = read_manifest(args.query_manifest)
        query_descriptors, query_descriptor_ids = load_descriptors(args.query_descriptors)
        query_descriptors_by_id = descriptor_table(query_rows, query_descriptors, query_descriptor_ids)
        query_available_ids = [
            int(row["id"]) for row in query_rows if int(row["id"]) in query_descriptors_by_id
        ]
    else:
        query_rows = db_rows
        query_descriptors_by_id = db_descriptors_by_id
        query_available_ids = db_available_ids

    if args.database_ids or args.query_ids:
        if not args.database_ids or not args.query_ids:
            raise RuntimeError("--database-ids 和 --query-ids 需要同时提供")
        database_ids = read_id_file(args.database_ids)
        query_ids = read_id_file(args.query_ids)
    elif separate_query:
        database_ids = sorted(db_available_ids)
        query_ids = sorted(query_available_ids)
    else:
        database_ids, query_ids = default_split(db_available_ids, args.split)

    output_dir = args.output_dir.resolve() if args.output_dir else args.descriptors.resolve().parent
    output_dir.mkdir(parents=True, exist_ok=True)
    summary, topk_rows = evaluate(
        db_rows,
        db_descriptors_by_id,
        query_rows,
        query_descriptors_by_id,
        database_ids,
        query_ids,
        args.positive_radius_m,
        sorted(set(args.top_k)),
        args.chunk_size,
        exclude_same_numeric_id=not separate_query,
    )
    summary.update(
        {
            "manifest": str(args.manifest.resolve()),
            "descriptors": str(args.descriptors.resolve()),
            "query_manifest": str(args.query_manifest.resolve()) if args.query_manifest else "",
            "query_descriptors": str(args.query_descriptors.resolve()) if args.query_descriptors else "",
            "split": args.split,
            "top_k": sorted(set(args.top_k)),
            "separate_query": separate_query,
        }
    )

    write_topk(output_dir / "topk_candidates.csv", topk_rows)
    with (output_dir / "retrieval_summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
