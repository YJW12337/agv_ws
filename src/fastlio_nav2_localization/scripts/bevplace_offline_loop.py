#!/usr/bin/env python3
"""将历史 FAST-LIO session 转成 BEVPlace++ 离线回环候选文件。

默认使用 A_all BEV 版本。脚本只负责候选检索，后续 small_gicp 几何验证和
位姿图优化交给 fastlio_loop_backend，避免把学习检索与几何后端混在一起。
"""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="生成 BEVPlace++ 离线回环候选边。")
    parser.add_argument("--session-dir", type=Path, required=True, help="包含 poses_raw.txt、poses_optimized.txt 和 keyframes/ 的 session。")
    parser.add_argument("--variant", default="A_all", choices=("A_all", "B_no_ceiling", "C_no_ground_no_ceiling"), help="默认 A_all，保留全部点云结构。")
    parser.add_argument("--output-dir", type=Path, default=None, help="BEV 数据目录；默认 <session>/bevplace_prepared_accum2。")
    parser.add_argument("--checkpoint", type=Path, default=Path("CNN_weight/model_best.pth.tar"), help="BEVPlace++ 模型权重。")
    parser.add_argument("--accumulate-neighbor-keyframes", type=int, default=2, help="anchor 前后累计的关键帧数量。")
    parser.add_argument("--min-id-gap", type=int, default=30, help="候选两端最小关键帧编号间隔。")
    parser.add_argument("--top-k", type=int, default=10, help="每帧保留的最大检索排名。")
    parser.add_argument("--descriptor-distance-threshold", type=float, default=0.10, help="L2 descriptor 距离上限。")
    parser.add_argument("--force-prepare", action="store_true", help="即使已有 manifest 也重建 BEV 图。")
    parser.add_argument("--force-descriptors", action="store_true", help="即使已有 descriptor 也重新提取。")
    # 地图坐标约定：默认是 RSAIRY 历史地图（z 前 / x 左 / y 上）。
    # Livox MID-360S 建的地图是 x 前 / y 左 / z 上，必须显式传 x/y/z 且符号全 +1，
    # 否则 BEV 图会按错误的水平面生成，检索结果整体错位。
    parser.add_argument("--source-forward-axis", choices=("x", "y", "z"), default="z")
    parser.add_argument("--source-left-axis", choices=("x", "y", "z"), default="x")
    parser.add_argument("--source-up-axis", choices=("x", "y", "z"), default="y")
    parser.add_argument("--source-forward-sign", type=float, default=-1.0)
    parser.add_argument("--source-left-sign", type=float, default=-1.0)
    parser.add_argument("--source-up-sign", type=float, default=1.0)
    return parser.parse_args()


def run(command: list[str]) -> None:
    print("[BEVPlace offline]", " ".join(command), flush=True)
    subprocess.run(command, check=True)


def write_loop_edges(topk_path: Path, output_path: Path, min_id_gap: int, top_k: int, threshold: float) -> int:
    with topk_path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))

    selected: list[dict[str, str]] = []
    seen: set[tuple[int, int]] = set()
    for row in rows:
        current_id = int(row["query_id"])
        candidate_id = int(row["db_id"])
        descriptor_distance = float(row["descriptor_distance"])
        # 只保留从较晚帧指向较早帧的长时间间隔候选，避免相邻帧的局部重叠被当作回环。
        if current_id <= candidate_id or current_id - candidate_id < min_id_gap:
            continue
        if int(row["rank"]) > top_k or descriptor_distance > threshold:
            continue
        key = (current_id, candidate_id)
        if key in seen:
            continue
        seen.add(key)
        selected.append(row)

    selected.sort(key=lambda row: (int(row["query_id"]), float(row["descriptor_distance"])))
    with output_path.open("w", encoding="utf-8") as stream:
        stream.write(
            "# current_id candidate_id yaw_diff_deg sc_distance current_pcd candidate_pcd "
            "source descriptor_score has_initial_guess\n"
        )
        for row in selected:
            stream.write(
                f"{row['query_id']} {row['db_id']} 0.0 0.0 "
                f"{row['query_pcd_path']} {row['db_pcd_path']} bevplace "
                f"{float(row['descriptor_distance']):.9f} 0\n"
            )
    return len(selected)


def main() -> None:
    args = parse_args()
    if args.min_id_gap < 1 or args.top_k < 1 or args.descriptor_distance_threshold <= 0.0:
        raise ValueError("min-id-gap、top-k 和 descriptor-distance-threshold 必须为正数")

    session_dir = args.session_dir.resolve()
    if not (session_dir / "poses_raw.txt").is_file() or not (session_dir / "keyframes").is_dir():
        raise RuntimeError(f"无效 session：需要 poses_raw.txt 和 keyframes/，当前为 {session_dir}")

    script_dir = Path(__file__).resolve().parent
    output_dir = (args.output_dir or session_dir / "bevplace_prepared_accum2").resolve()
    variant_dir = output_dir / args.variant
    manifest_path = variant_dir / "manifest.csv"
    descriptor_path = variant_dir / "descriptors_bevplace.npz"
    topk_path = variant_dir / "topk_candidates.csv"
    loop_edges_path = session_dir / f"loop_edges_bevplace_{args.variant}.txt"

    if args.force_prepare or not manifest_path.is_file():
        run([
            sys.executable, str(script_dir / "bevplace_prepare_dataset.py"),
            "--session-dir", str(session_dir),
            # 首次离线回环尚未产生 poses_optimized.txt，必须以建图阶段保存的 raw 位姿建库。
            "--poses-file", "poses_raw.txt",
            "--output-dir", str(output_dir),
            "--accumulate-neighbor-keyframes", str(args.accumulate_neighbor_keyframes),
            "--source-forward-axis", args.source_forward_axis,
            "--source-left-axis", args.source_left_axis,
            "--source-up-axis", args.source_up_axis,
            "--source-forward-sign", str(args.source_forward_sign),
            "--source-left-sign", str(args.source_left_sign),
            "--source-up-sign", str(args.source_up_sign),
        ])

    if args.force_descriptors or not descriptor_path.is_file():
        run([
            sys.executable, str(script_dir / "bevplace_extract_descriptors.py"),
            "--bev-dir", str(variant_dir),
            "--checkpoint", str(args.checkpoint.resolve()),
            "--bevplace-code-dir", str(script_dir),
            "--batch-size", "8",
        ])

    run([
        sys.executable, str(script_dir / "bevplace_retrieval_eval.py"),
        "--manifest", str(manifest_path),
        "--descriptors", str(descriptor_path),
        "--split", "all_cross",
        "--top-k", str(max(args.top_k, 20)),
        "--positive-radius-m", "3.0",
        "--output-dir", str(variant_dir),
    ])
    candidate_count = write_loop_edges(
        topk_path, loop_edges_path, args.min_id_gap, args.top_k, args.descriptor_distance_threshold
    )
    summary = {
        "session_dir": str(session_dir),
        "variant": args.variant,
        "candidate_count": candidate_count,
        "loop_edges_file": str(loop_edges_path),
        "min_id_gap": args.min_id_gap,
        "top_k": args.top_k,
        "descriptor_distance_threshold": args.descriptor_distance_threshold,
    }
    summary_path = session_dir / f"bevplace_offline_{args.variant}_summary.json"
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
