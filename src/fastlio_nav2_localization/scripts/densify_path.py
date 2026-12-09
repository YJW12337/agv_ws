#!/usr/bin/env python3
# ============================================================================
# densify_path.py — 把录制路径按固定间距加密 (每段最多 spacing 米一个点)
#
# 为什么需要它:
#   示教路径的点是「人开到位才打点」的, 稀疏的地方一段就是几十米 (本次那条大直线
#   87.9m 只有首尾两个点)。路径点太稀有两个后果:
#     1. 回放/停靠是按路径点插值出来的, 点稀的地方插值只剩直线段, 录下来的
#        微小弧度全丢了;
#     2. waypoint_docking 的 dock_route_idx 是把停靠点吸附到最近的路线点上,
#        点稀时吸附误差能到几米。
#   加密只增加「共线的中间点」, 不改变路径形状: 每段按 ceil(L/spacing) 等分,
#   顶点仍保留原始坐标, 中间点线性插值 x/y/yaw/时间戳。
#
# 对 path_follower(in_place) 的影响:
#   到点判定后会用 bearing_err 和 in_place_skip_deg(默认 3°) 比对, 共线就
#   「不停车继续直行」。加密点都在原线段上, 方位差≈0, 所以不会多停; 只有真正的
#   拐点才触发原地转。注意它不会改变直行期间车头缓慢漂移这件事 (那是另一码事)。
#
# 用法:
#   python3 densify_path.py <输入.yaml> [--spacing 5.0] [--out <输出.yaml>]
#
# 默认输出到同目录 <原名>_dense<间距>m.yaml, 格式与 path_recorder 一致,
# path_loader / waypoint_docking / map_path_editor 都能直接读。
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


def total_len(pts):
    return sum(dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def max_gap(pts):
    return max((dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)), default=0.0)


def wrap(a):
    """角度归一到 (-pi, pi], 插值时走最短弧, 免得 ±180° 处绕一圈。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def densify(points, spacing):
    """每段等分成 ceil(L/spacing) 份, 顶点原样保留。"""
    out = [list(points[0])]
    for i in range(len(points) - 1):
        a, b = points[i], points[i + 1]
        L = dist(a, b)
        n = max(1, int(math.ceil(L / spacing - 1e-9)))   # 份数; L<=spacing 时为 1
        dyaw = wrap(b[2] - a[2])
        for k in range(1, n):
            t = k / n
            out.append([a[0] + (b[0] - a[0]) * t,
                        a[1] + (b[1] - a[1]) * t,
                        wrap(a[2] + dyaw * t),           # 保持落在 (-pi, pi]
                        a[3] + (b[3] - a[3]) * t])
        out.append(list(b))
    return out


def write_yaml(path, global_frame, robot_frame, points, spacing):
    total = total_len(points)
    duration = points[-1][3] - points[0][3]
    with open(path, "w") as f:
        f.write("# 示教路径 — 由 densify_path.py 加密\n")
        f.write(f"# 加密间距: {spacing:.2f} m (顶点保留原始坐标, 中间点线性插值)\n")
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
    parser = argparse.ArgumentParser(description="按固定间距加密示教路径")
    parser.add_argument("input", help="输入 recorded_path YAML")
    parser.add_argument("--spacing", type=float, default=5.0,
                        help="最大点间距 (m), 默认 5.0")
    parser.add_argument("--out", default="", help="输出 YAML (默认 <原名>_dense<N>m.yaml)")
    args = parser.parse_args()

    if args.spacing <= 0.0:
        print("[!] --spacing 必须 > 0", file=sys.stderr)
        return 1
    if not os.path.isfile(args.input):
        print(f"[!] 找不到输入文件: {args.input}", file=sys.stderr)
        return 1

    global_frame, robot_frame, raw = parse_path(args.input)
    out = densify(raw, args.spacing)

    out_path = args.out or os.path.join(
        os.path.dirname(os.path.abspath(args.input)),
        os.path.splitext(os.path.basename(args.input))[0]
        + f"_dense{args.spacing:g}m.yaml")
    write_yaml(out_path, global_frame, robot_frame, out, args.spacing)

    print(f"输入: {args.input}")
    print(f"输出: {out_path}")
    print(f"点数    : {len(raw)} -> {len(out)}  (插入 {len(out) - len(raw)} 个)")
    print(f"总长    : {total_len(raw):.2f} m -> {total_len(out):.2f} m  (加密不该改长度)")
    print(f"最大间距: {max_gap(raw):.2f} m -> {max_gap(out):.2f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
