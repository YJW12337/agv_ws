#!/usr/bin/env python3
# ============================================================================
# clean_recorded_path.py — 离线清理录制路径, 消除定位跳变造成的折点
#
# 问题: 录制路径时 map→odom 定位修正会产生两类假弯:
#   1. 跳变对: 相邻两点时间只差 ~0.1s, 位置却横移 0.2~0.3m (瞬时速度远超物理上限)。
#   2. 静止毛球: 机器人停着不动时定位漂移, 在同一个位置画出一团锯齿。
#   这些假弯在回放时会让 path_follower 大幅转弯、急刹、不顺畅。
#
# 方法: 用时间戳区分「真转弯」(几秒内逐渐转向) 和「定位跳变」(0.1s 内横移)。
#   1. 速度滤波  — 相邻点瞬时速度 > vmax 判为跳变, 丢弃。
#   2. 距离抽稀  — 空间距离 < mindist 的点合并 (消除静止毛球)。
#   3. DP 简化   — 几何上再压掉残余小锯齿 (epsilon)。
#   4. 重算 yaw  — 用路径切向重算朝向, 抹掉录制的 yaw 噪声, 让 Stanley/插值一致。
#
# 用法:
#   python3 clean_recorded_path.py <输入.yaml> [--vmax 1.0] [--mindist 1.0] \
#       [--epsilon 0.1] [--out <输出.yaml>]
#
# 默认输出到同目录 <原名>_cleaned.yaml, 格式与 path_recorder 一致, path_loader 可直接加载。
# ============================================================================

import argparse
import math
import os
import re
import sys


def parse_path(path):
    """解析 path_recorder 生成的 YAML, 返回 (global_frame, robot_frame, points)。"""
    points = []
    global_frame = "map"
    robot_frame = "base_footprint"
    with open(path, "r") as f:
        for line in f:
            m = re.match(
                r"\s*-\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*"
                r"([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\]", line)
            if m:
                points.append([float(m.group(1)), float(m.group(2)),
                               float(m.group(3)), float(m.group(4))])
            else:
                gm = re.match(r'\s*global_frame:\s*"([^"]+)"', line)
                if gm:
                    global_frame = gm.group(1)
                rm = re.match(r'\s*robot_frame:\s*"([^"]+)"', line)
                if rm:
                    robot_frame = rm.group(1)
    if len(points) < 2:
        raise ValueError(f"路径点数不足: {len(points)} < 2")
    return global_frame, robot_frame, points


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def max_turn(pts):
    """相邻线段最大转角 (度), 用于评估残留折点。"""
    mx = 0.0
    for i in range(1, len(pts) - 1):
        a1 = math.atan2(pts[i][1] - pts[i - 1][1], pts[i][0] - pts[i - 1][0])
        a2 = math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
        d = a2 - a1
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        mx = max(mx, abs(math.degrees(d)))
    return mx


def total_len(pts):
    return sum(dist(pts[i], pts[i - 1]) for i in range(1, len(pts)))


def speed_filter(points, vmax):
    """丢弃瞬时速度 > vmax 的定位跳变点。"""
    if not points:
        return points
    out = [points[0]]
    for p in points[1:]:
        d = dist(out[-1], p)
        dt = p[3] - out[-1][3]
        v = d / dt if dt > 1e-6 else float("inf")
        if v > vmax:
            continue  # 物理不可能的速度 = 定位跳变
        out.append(p)
    return out


def distance_decimate(points, mindist):
    """空间距离 < mindist 的点合并, 消除静止毛球。"""
    if not points:
        return points
    out = [points[0]]
    for p in points[1:]:
        if dist(out[-1], p) >= mindist:
            out.append(p)
    return out


def dp_simplify(points, epsilon):
    """Douglas-Peucker, 返回保留点的下标 (按输入顺序)。"""
    if len(points) <= 2:
        return list(range(len(points)))

    def _dp(lo, hi):
        if hi - lo <= 1:
            return [lo, hi]
        x0, y0 = points[lo][0], points[lo][1]
        x1, y1 = points[hi][0], points[hi][1]
        dx, dy = x1 - x0, y1 - y0
        len2 = dx * dx + dy * dy
        max_d2, max_i = -1.0, lo
        for i in range(lo + 1, hi):
            if len2 < 1e-12:
                d2 = (points[i][0] - x0) ** 2 + (points[i][1] - y0) ** 2
            else:
                t = max(0.0, min(1.0, ((points[i][0] - x0) * dx +
                                       (points[i][1] - y0) * dy) / len2))
                px, py = x0 + t * dx, y0 + t * dy
                d2 = (points[i][0] - px) ** 2 + (points[i][1] - py) ** 2
            if d2 > max_d2:
                max_d2, max_i = d2, i
        if max_d2 > epsilon * epsilon:
            left = _dp(lo, max_i)
            right = _dp(max_i, hi)
            left.pop()
            return left + right
        return [lo, hi]

    return _dp(0, len(points) - 1)


def recompute_yaw(points):
    """用路径切向重算每点 yaw, 抹掉录制朝向噪声。"""
    for i in range(len(points) - 1):
        points[i][2] = math.atan2(points[i + 1][1] - points[i][1],
                                  points[i + 1][0] - points[i][0])
    if len(points) >= 2:
        points[-1][2] = points[-2][2]
    return points


def write_yaml(path, global_frame, robot_frame, points):
    """按 path_recorder 相同格式写回, path_loader 可直接加载。"""
    total = total_len(points)
    duration = points[-1][3] - points[0][3] if len(points) >= 2 else 0.0
    with open(path, "w") as f:
        f.write("# 录制路径 (已清理折点) — teach-and-repeat 示教路径\n")
        f.write(f"# 顶点数: {len(points)}\n")
        f.write(f"# 总长度: {total:.2f} m\n")
        f.write(f"# 持续时间: {duration:.1f} s\n")
        f.write("# 格式: [x, y, yaw, timestamp_sec]\n\n")
        f.write("/* path_recorder */:\n")
        f.write("  ros__parameters:\n")
        f.write(f'    global_frame: "{global_frame}"\n')
        f.write(f'    robot_frame: "{robot_frame}"\n')
        f.write("    recorded_path:\n")
        for p in points:
            f.write(f"      - [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}, {p[3]:.6f}]\n")


def main():
    ap = argparse.ArgumentParser(description="清理录制路径的定位跳变折点")
    ap.add_argument("input", help="path_recorder 输出的 recorded_path_*.yaml")
    ap.add_argument("--vmax", type=float, default=1.0,
                    help="瞬时速度上限 (m/s), 超过视为定位跳变 (默认 1.0, 机器人上限 0.25)")
    ap.add_argument("--mindist", type=float, default=1.0,
                    help="空间抽稀最小间距 (m), 消除静止毛球 (默认 1.0)")
    ap.add_argument("--epsilon", type=float, default=0.1,
                    help="DP 简化精度 (m), 压掉残余小锯齿 (默认 0.1)")
    ap.add_argument("--out", default="",
                    help="输出路径; 默认 <输入>_cleaned.yaml")
    args = ap.parse_args()

    global_frame, robot_frame, pts = parse_path(args.input)
    raw_n = len(pts)
    raw_len = total_len(pts)
    raw_turn = max_turn(pts)

    out = speed_filter(pts, args.vmax)
    out = distance_decimate(out, args.mindist)
    idx = dp_simplify(out, args.epsilon)
    out = [out[i] for i in idx]
    out = recompute_yaw(out)

    if args.out:
        out_path = args.out
    else:
        base, ext = os.path.splitext(args.input)
        out_path = base + "_cleaned" + ext

    write_yaml(out_path, global_frame, robot_frame, out)

    print("=" * 60)
    print(f"输入: {args.input}")
    print(f"输出: {out_path}")
    print("-" * 60)
    print(f"点数    : {raw_n} -> {len(out)}")
    print(f"总长    : {raw_len:.2f} m -> {total_len(out):.2f} m "
          f"(减少 {raw_len - total_len(out):.2f} m 锯齿里程)")
    print(f"最大转角: {raw_turn:.1f}° -> {max_turn(out):.1f}°")
    print("=" * 60)


if __name__ == "__main__":
    main()
