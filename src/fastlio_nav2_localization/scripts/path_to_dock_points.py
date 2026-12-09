#!/usr/bin/env python3
# ============================================================================
# path_to_dock_points.py — 从（拼接后的）路径自动生成停靠点表
#
# 用途: 「每段路径的起点/终点都是停靠点」——分段录制拼出来的路线上, 每个接缝
#       就是一次拐弯。把路线起点、每个拐点、终点都变成停靠点, 回放时每到一处
#       就先纠偏一次, 保证每一段直线的前后都被定位修正过。
#
# 生成的停靠点朝向 = 「到达时」的车头朝向（拐点前一段的朝向）, 这是必须的:
# waypoint_docking 的到站判定要求位置和朝向同时达标, 写后一段的朝向会因为
# 90° 的航向差永远判不到达。
#
# 用法:
#   ros2 run fastlio_nav2_localization path_to_dock_points.py route.yaml
#     [-o dock_points.yaml] [--corner-deg 30] [--stay 3.0] [--min-gap 0.3]
#     [--no-start] [--no-end]
#
# 说明:
#   - 相邻两点朝向变化 >= corner_deg 视为拐点（原地转向点是同一位置、朝向突变,
#     同样会被识别）。
#   - 生成的停靠点间距 < min_gap 的会被合并（保留先出现的那个）。
#   - 输出格式与 waypoint_docking 的 ~/save 一致, 可直接 points_file:= 加载;
#     文件头顺带写了 route_file, 这样只给 points_file 也能把路线一起加载。
#   - 路径必须是 map 坐标 (global_frame: "map")。odom 坐标的路径每次开机都是
#     新世界帧, 生成的停靠点跨重启没有意义 —— 这种情况会告警。
# ============================================================================

import argparse
import math
import os
import sys

import yaml


def norm(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def load_path(filepath: str):
    """读 path_recorder 格式 YAML → (global_frame, [(x, y, yaw), ...])."""
    with open(filepath, "r") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError("顶层不是 mapping")

    params = None
    for value in data.values():
        if isinstance(value, dict) and "ros__parameters" in value:
            params = value["ros__parameters"]
            break
    if params is None:
        raise ValueError("缺少 ros__parameters")

    raw = params.get("recorded_path", [])
    if len(raw) < 2:
        raise ValueError(f"路径点数不足: {len(raw)} < 2")

    pts = [(float(e[0]), float(e[1]), float(e[2])) for e in raw]
    return params.get("global_frame", "map"), pts


def pick_dock_points(pts, corner_deg: float, min_gap: float,
                     include_start: bool, include_end: bool):
    """返回 [(idx, x, y, yaw, 来源)] —— 起点 + 拐点 + 终点, 相邻过近的合并."""
    n = len(pts)
    thr = math.radians(corner_deg)
    cand = []

    if include_start:
        cand.append((0, pts[0][0], pts[0][1], pts[0][2], "起点"))

    # 拐点: 朝向在 i 处突变 → 拐点在 i-1 (到达点), 用到达时的朝向 pts[i-1].yaw
    for i in range(1, n):
        dyaw = abs(norm(pts[i][2] - pts[i - 1][2]))
        if dyaw >= thr:
            k = i - 1
            cand.append((k, pts[k][0], pts[k][1], pts[k][2],
                         f"拐点 {math.degrees(dyaw):.0f}°"))

    if include_end:
        k = n - 1
        cand.append((k, pts[k][0], pts[k][1], pts[k][2], "终点"))

    # 原位去重 + 相邻过近合并（拐点与起点/终点可能重合）
    out = []
    for item in cand:
        if out and math.hypot(item[1] - out[-1][1], item[2] - out[-1][2]) < min_gap:
            continue
        out.append(item)
    return out


def write_dock_points(path: str, route_path: str, frame: str,
                      picks, stay_sec: float, corner_deg: float, min_gap: float):
    with open(path, "w") as f:
        f.write("# 停靠点列表 — 由 path_to_dock_points 生成\n")
        f.write(f"# 来源路径: {route_path}\n")
        f.write(f"# 规则: 起点 + 相邻朝向变化 >= {corner_deg:.0f}° 的拐点 + 终点, "
                f"间距 < {min_gap:.2f}m 已合并\n")
        f.write("# 朝向 = 到达时的车头朝向（拐点前一段的朝向）\n")
        f.write("# 格式: [x, y, yaw, stay_sec]\n\n")
        f.write("waypoint_docking:\n")
        f.write("  ros__parameters:\n")
        f.write(f"    global_frame: \"{frame}\"\n")
        f.write(f"    default_stay_sec: {stay_sec:.1f}\n")
        f.write(f"    route_file: \"{os.path.abspath(route_path)}\"\n")
        f.write("    dock_points:\n")
        for _idx, x, y, yaw, _why in picks:
            f.write(f"      - [{x:.3f}, {y:.3f}, {yaw:.3f}, {stay_sec:.1f}]"
                    f"   # {_why}\n")


def main():
    ap = argparse.ArgumentParser(
        description="从路径 YAML 生成停靠点 YAML (起点 + 拐点 + 终点)")
    ap.add_argument("path_file", help="路径 YAML (path_recorder / path_joiner 输出)")
    ap.add_argument("-o", "--out", default="", help="输出文件 (默认 <原名>_dock_points.yaml)")
    ap.add_argument("--corner-deg", type=float, default=30.0,
                    help="相邻两点朝向变化达到多少度算拐点 (默认 30)")
    ap.add_argument("--stay", type=float, default=3.0,
                    help="每个停靠点的停靠时长 (s, 默认 3; 纠偏结束后才开始计时)")
    ap.add_argument("--min-gap", type=float, default=0.30,
                    help="停靠点最小间距, 更近的合并 (m, 默认 0.30)")
    ap.add_argument("--no-start", action="store_true", help="不加路线起点停靠点")
    ap.add_argument("--no-end", action="store_true", help="不加路线终点停靠点")
    args, _unknown = ap.parse_known_args()

    frame, pts = load_path(args.path_file)
    if frame != "map":
        print(f"⚠️  路径坐标系是 '{frame}' 而不是 'map'。\n"
              f"    odom 坐标每次开机都是新世界帧, 这样生成的停靠点跨重启无效。\n"
              f"    要跨重启用请用 odom_frame:=map 录制。", file=sys.stderr)

    picks = pick_dock_points(pts, args.corner_deg, args.min_gap,
                             not args.no_start, not args.no_end)
    if len(picks) < 2:
        print("❌ 生成的停靠点少于 2 个, 检查路径或 --corner-deg", file=sys.stderr)
        return 1

    out = args.out or (os.path.splitext(args.path_file)[0] + "_dock_points.yaml")
    write_dock_points(out, args.path_file, frame, picks,
                      args.stay, args.corner_deg, args.min_gap)

    print(f"📁 已写入: {out} — {len(picks)} 个停靠点 "
          f"(间距 {args.min_gap:.2f}m 合并, 停靠 {args.stay:.1f}s/点)")
    for i, (idx, x, y, yaw, why) in enumerate(picks, 1):
        print(f"   #{i}  路径点 {idx:>3}  ({x:8.3f}, {y:8.3f})  "
              f"yaw {math.degrees(yaw):7.1f}°  {why}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
