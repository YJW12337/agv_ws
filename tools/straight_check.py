#!/usr/bin/env python3
"""从 path_follower 导航日志量「直线航向漂移」，并给出每段的姿态（roll/pitch）范围。

用法:
    python3 tools/straight_check.py mapping_sessions/导航log/nav_follow_xxx.log

判读:
    差 = 位姿 yaw 变化 − 实际行进方向变化
    行进方向用首尾各 20% 的点做直线拟合（长基线，不受短基线噪声影响），
    所以这个差值不受 map->odom 改动影响，专门量「定位航向 vs 真实运动」的偏差。
    差为正 = 航向估计往左漂。

    最后两列 roll/pitch 来自导航日志第 19/20 列（2026-11-17 起才有）。
    把「漂移大的段」和「姿态变化大的段」对上，就能判断漂移是不是姿态耦合引起的。
"""
import math
import sys


def fit_dir(pts):
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    th = 0.5 * math.atan2(2 * sxy, sxx - syy)
    ex = pts[-1][0] - pts[0][0]
    ey = pts[-1][1] - pts[0][1]
    if ex * math.cos(th) + ey * math.sin(th) < 0:
        th += math.pi
    return math.degrees(math.atan2(math.sin(th), math.cos(th)))


def unwrap(v):
    out = [v[0]]
    for x in v[1:]:
        out.append(out[-1] + ((x - out[-1] + 180) % 360) - 180)
    return out


def main(path):
    rows = []
    for line in open(path, errors="replace"):
        if line.startswith("#"):
            continue
        c = line.strip().split(",")
        if len(c) < 18 or ":" not in c[0]:
            continue
        try:
            hh, mm, ss = c[0].split(":")
            t = int(hh) * 3600 + int(mm) * 60 + float(ss)
            roll = float(c[18]) if len(c) > 19 else float("nan")
            pitch = float(c[19]) if len(c) > 19 else float("nan")
            rows.append((t, c[0][:8], float(c[3]), float(c[4]), float(c[5]),
                         float(c[11]), float(c[7]), float(c[17]), roll, pitch))
        except ValueError:
            pass
    segs, cur = [], []
    for r in rows:
        if r[5] > 0.10:
            cur.append(r)
        else:
            if len(cur) >= 60:
                segs.append(cur)
            cur = []
    if len(cur) >= 60:
        segs.append(cur)

    print("%-9s %-9s %7s %9s %10s %8s %10s  %s" % (
        "起", "终", "距离", "位姿Δyaw", "行进方向Δ", "差", "漂移率", "姿态范围"))
    total_drift = 0.0
    total_dist = 0.0
    for s in segs:
        d = math.hypot(s[-1][2] - s[0][2], s[-1][3] - s[0][3])
        if d < 20:
            continue
        k = max(20, len(s) // 5)
        a = fit_dir([(r[2], r[3]) for r in s[:k]])
        b = fit_dir([(r[2], r[3]) for r in s[-k:]])
        dtr = ((b - a + 180) % 360) - 180
        if abs(dtr) > 20:          # 弯道段，直线漂移没意义
            continue
        ys = unwrap([r[4] for r in s])
        dy = ys[-1] - ys[0]
        total_drift += dy - dtr
        total_dist += d
        rr = [r[8] for r in s if r[8] == r[8]]
        pp = [r[9] for r in s if r[9] == r[9]]
        pose = ("roll[%+.2f,%+.2f] pitch[%+.2f,%+.2f]" % (min(rr), max(rr), min(pp), max(pp))
                if rr else "(旧日志无姿态列)")
        print("%-9s %-9s %6.1fm %+8.2f° %+9.2f° %+7.2f° %+8.3f°/m  %s" % (
            s[0][1], s[-1][1], d, dy, dtr, dy - dtr, (dy - dtr) / d, pose))
    if total_dist > 0:
        print("\n合计 %.0f m：净漂 %+.2f°，平均 %+.3f °/m" % (
            total_dist, total_drift, total_drift / total_dist))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "")
