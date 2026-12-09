#!/usr/bin/env python3
"""对比「示教路径」和「地图自由空间中心线」，并画一张俯视叠加图。

用法:
    python3 tools/path_centerline_check.py \
        --path mapping_sessions/<session>/recorded_path_xxx.yaml \
        --grid mapping_sessions/<session>/raycast_occupancy_grid.csv \
        --png  /tmp/path_overlay.png

原理:
    1. 把 raycast_occupancy_grid.csv 里的 free / occupied 栅格（5cm）铺成图，
       occupied 和 unknown 都当障碍。
    2. 对自由空间做距离变换 → 每个格子到最近障碍的距离。
       这条距离场的«山脊»(局部最大)就是自由空间的中心线/中轴。
    3. 路径上每点沿左法向 n 采样 ±3m，找离路径最近的那条山脊 s*。
       路径相对中心线的横向偏移 = −s*（正 = 路径偏左）。
    4. 按直段汇总，并给出四等份的偏移变化（斜度）。

    --png 会输出一张俯视图：灰=自由、黑=障碍、黄=未知、红=路径、绿=中心线。

判读:
    |偏移| < 0.10m  → 路径基本在通道中间。
    斜度 40m 差 >0.3m → 路径相对通道是斜的。
    中心线离路径 >2m 或偏移乱跳 → 这里不是窄通道（可能是大厅），
    这种地方「中心线」没有意义，看 PNG 更直观。
"""
import argparse
import csv
import math
import re

import numpy as np
from scipy.ndimage import distance_transform_edt

RES = 0.05          # 栅格分辨率（由 ix/map_x 反推：Δmap_x/Δix = 0.05）


def load_path(p):
    pts = []
    for line in open(p):
        m = re.match(r"\s*-\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,", line)
        if m:
            pts.append((float(m.group(1)), float(m.group(2))))
    return np.array(pts)


def load_grid(csv_path, x0, y0, x1, y1):
    nx, ny = int((x1 - x0) / RES) + 2, int((y1 - y0) / RES) + 2
    occ = np.zeros((ny, nx), bool)
    free = np.zeros((ny, nx), bool)
    n = 0
    with open(csv_path) as f:
        for row in csv.reader(f):
            if row[0] == "ix":
                continue
            try:
                x, y, st = float(row[2]), float(row[3]), row[9]
            except (ValueError, IndexError):
                continue
            if not (x0 <= x < x1 and y0 <= y < y1):
                continue
            ix, iy = int((x - x0) / RES), int((y - y0) / RES)
            if st == "free":
                free[iy, ix] = True
            elif st == "occupied":
                occ[iy, ix] = True
            n += 1
    return free, occ, n


def split_legs(path, tol=5.0):
    legs, s = [], 0
    d = np.diff(path, axis=0)
    hd = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    for i in range(1, len(hd)):
        if abs((hd[i] - hd[s] + 180) % 360 - 180) > tol:
            legs.append((s, i))
            s = i
    legs.append((s, len(hd)))
    return legs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--path", required=True)
    ap.add_argument("--grid", required=True)
    ap.add_argument("--png")
    ap.add_argument("--leg-min", type=float, default=8.0)
    ap.add_argument("--reach", type=float, default=3.0)
    a = ap.parse_args()

    path = load_path(a.path)
    x0, y0 = path.min(0) - 6
    x1, y1 = path.max(0) + 6
    free, occ, n = load_grid(a.grid, x0, y0, x1, y1)
    passable = free & ~occ
    dist = distance_transform_edt(passable, sampling=RES)
    print("路径 %d 顶点, 栅格 %d 行, 可通行 %.0f m^2" % (len(path), n, passable.sum() * RES * RES))

    def clearance(pts):
        ix = np.clip(((pts[:, 0] - x0) / RES).round().astype(int), 0, dist.shape[1] - 1)
        iy = np.clip(((pts[:, 1] - y0) / RES).round().astype(int), 0, dist.shape[0] - 1)
        return dist[iy, ix]

    cell = np.argwhere(occ) * RES + np.array([x0, y0])
    MINHITS, BIN = 4, 0.25          # 每 0.25m 至少 4 格才算「墙」，滤掉孤立噪点
    print("\n%-4s %7s %8s %7s %8s %8s %6s   %s" % (
        "段", "长度m", "偏移均值", "σ", "左/右墙m", "清空率", "斜度m", "四等份偏移(左→右)"))
    for k, (i0, i1) in enumerate(split_legs(path)):
        p0, p1 = path[i0], path[i1]
        u = p1 - p0
        L = float(np.hypot(*u))
        if L < a.leg_min:
            continue
        u /= L
        nv = np.array([-u[1], u[0]])
        d = cell - p0
        al, la = d @ u, d @ nv
        near = (np.abs(la) <= a.reach) & (np.abs(la) > 0.2)
        along = np.arange(0.0, L + 1e-9, 0.5)
        off, DL, DR, P = [], [], [], p0 + np.outer(along, u)
        for s0 in along:
            m = near & (np.abs(al - s0) <= 2.5)
            lat = la[m]
            if m.sum() < 8:
                off.append(np.nan); DL.append(np.nan); DR.append(np.nan); continue
            bins = np.arange(BIN, a.reach + 1e-9, BIN)
            hl, _ = np.histogram(-lat[lat < 0], bins=bins)
            hr, _ = np.histogram(lat[lat > 0], bins=bins)
            li = int(np.argmax(hl >= MINHITS)) if (hl >= MINHITS).any() else -1
            ri = int(np.argmax(hr >= MINHITS)) if (hr >= MINHITS).any() else -1
            if li < 0 or ri < 0:
                off.append(np.nan); DL.append(np.nan); DR.append(np.nan); continue
            dl, dr = BIN * (li + 1), BIN * (ri + 1)
            DL.append(dl); DR.append(dr); off.append((dr - dl) / 2.0)
        off = np.array(off); DL = np.array(DL); DR = np.array(DR)
        ok = np.isfinite(off)
        if ok.sum() < 5:
            print("%-4d %7.1f  (两侧找不到墙：这里不是通道)" % (k, L))
            continue
        quarters = []
        for q in range(4):
            m = ok & (along >= L * q / 4) & (along < L * (q + 1) / 4)
            quarters.append(np.nanmean(off[m]) if m.sum() >= 3 else np.nan)
        good = [q for q in quarters if np.isfinite(q)]
        sk = (good[-1] - good[0]) if len(good) >= 2 else np.nan
        print("%-4d %7.1f %+8.3f %7.3f %4.2f/%-4.2f %8.2f %6s   %s" % (
            k, L, np.nanmean(off), np.nanstd(off), np.nanmedian(DL), np.nanmedian(DR),
            clearance(P).mean(),
            ("%+.2f" % sk) if np.isfinite(sk) else "  n/a",
            " ".join(("%+.2f" % q) if np.isfinite(q) else " n/a" for q in quarters)))
    print("\n偏移 = 路径相对左右墙中线的横向位置，正 = 路径偏左。")
    print("左/右墙 = 路径到两侧墙面(0.25m 网格、≥%d 格)的距离中位数。\n" % MINHITS)

    if a.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=((x1 - x0) * 0.12 + 3, (y1 - y0) * 0.12 + 2), dpi=130)
        ax.imshow(np.where(occ, 0.0, np.where(free, 0.85, 1.0)),
                  cmap="gray", origin="lower", vmin=0, vmax=1,
                  extent=[x0, x0 + free.shape[1] * RES, y0, y0 + free.shape[0] * RES])
        ax.plot(path[:, 0], path[:, 1], "r-", lw=1.6, label="path")
        ax.plot(path[:, 0], path[:, 1], "r.", ms=3)
        ax.set_aspect("equal")
        ax.set_xlabel("map x [m]")
        ax.set_ylabel("map y [m]")
        ax.legend(loc="upper right", fontsize=7)
        ax.set_title("path vs map (black=occupied, gray=free, white=unknown)")
        fig.tight_layout()
        fig.savefig(a.png)
        print("\nPNG:", a.png)


if __name__ == "__main__":
    main()
