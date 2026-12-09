#!/usr/bin/env python3
"""从全局点云地图里挑「柱子」当绝对参照锚点，输出到 YAML。

用法:
    python3 tools/extract_column_anchors.py \
        --map mapping_sessions/<session>/red_yellow_removed_map.pcd \
        --out mapping_sessions/<session>/column_anchors.yaml \
        --bbox 0,-40,110,-15          # map 系 x0,y0,x1,y1，可多次给

筛选条件（针对「竖直、细、高」的结构）:
    - 0.10 m 栅格里单格点数 ≥15，且 z 跨度 > min-height（默认 1.4 m）
    - 连通簇 footprint 面积 0.03~2.0 m²、长宽比 ≤2.5（排除墙/货架长条）

判读:
    输出里 x/y 等距排列（比如 8 m 一个）的一串，基本就是建筑柱；
    间距不规则、贴着货架排的，多半是货架立柱，不能当永久参照。

坐标系:
    地图 PCD 是 FAST-LIO 原始轴，默认做验证器同款重映射
    ros_x=-raw_z, ros_y=-raw_x, ros_z=+raw_y（--no-remap 可关）。
"""
import argparse
import re

import numpy as np
from scipy.ndimage import find_objects, label

RAW_TO_ROS = np.array([[0.0, 0.0, -1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, 1.0, 0.0]])


def load_pcd_bbox(path, lo, hi, remap=True):
    with open(path, "rb") as f:
        head = f.read(4096)
        marker = b"DATA binary\n"
        pos = head.find(marker)
        if pos < 0:
            raise SystemExit("只支持 DATA binary 的 PCD")
        txt = head[:pos].decode("ascii", "replace")
        npts = int(re.search(r"POINTS\s+(\d+)", txt).group(1))
        fields = re.search(r"FIELDS\s+(.*)", txt).group(1).split()
        stride = 4 * len(fields)
    dt = np.dtype([(f, "<f4") for f in fields] + [("_pad", "V%d" % (stride - 12))])
    off = pos + len(marker)
    out, step = [], 2_000_000
    for i in range(0, npts, step):
        a = np.fromfile(path, dtype=dt, count=min(step, npts - i), offset=off + i * stride)
        xyz = np.stack([a["x"].astype("f8"), a["y"].astype("f8"), a["z"].astype("f8")], 1)
        if remap:
            xyz = xyz @ RAW_TO_ROS.T
        m = (xyz[:, 0] > lo[0]) & (xyz[:, 0] < hi[0]) & (xyz[:, 1] > lo[1]) & (xyz[:, 1] < hi[1])
        if m.any():
            out.append(xyz[m])
    if not out:
        raise SystemExit("bbox 内没有点")
    return np.concatenate(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--bbox", action="append", required=True, help="x0,y0,x1,y1")
    ap.add_argument("--res", type=float, default=0.10)
    ap.add_argument("--min-height", type=float, default=1.4)
    ap.add_argument("--min-hits", type=int, default=15)
    ap.add_argument("--min-area", type=float, default=0.03)
    ap.add_argument("--max-area", type=float, default=2.0)
    ap.add_argument("--max-aspect", type=float, default=2.5)
    ap.add_argument("--no-remap", action="store_true")
    a = ap.parse_args()

    anchors = []
    for b in a.bbox:
        x0, y0, x1, y1 = [float(v) for v in b.split(",")]
        X = load_pcd_bbox(a.map, (x0, y0), (x1, y1), remap=not a.no_remap)
        ix = ((X[:, 0] - x0) / a.res).astype(int)
        iy = ((X[:, 1] - y0) / a.res).astype(int)
        W = (iy.max() + 2, ix.max() + 2)
        zmin = np.full(W, 9e9)
        zmax = np.full(W, -9e9)
        cnt = np.zeros(W, int)
        np.minimum.at(zmin, (iy, ix), X[:, 2])
        np.maximum.at(zmax, (iy, ix), X[:, 2])
        np.add.at(cnt, (iy, ix), 1)
        tall = (cnt >= a.min_hits) & ((zmax - zmin) > a.min_height)
        L, _ = label(tall, structure=np.ones((3, 3)))
        for i, sl in enumerate(find_objects(L), 1):
            if sl is None:
                continue
            m = L[sl] == i
            area = m.sum() * a.res * a.res
            h = sl[0].stop - sl[0].start
            w = sl[1].stop - sl[1].start
            if not (a.min_area <= area <= a.max_area):
                continue
            if max(h, w) / max(1, min(h, w)) > a.max_aspect:
                continue
            cy = y0 + (sl[0].start + sl[0].stop) / 2 * a.res
            cx = x0 + (sl[1].start + sl[1].stop) / 2 * a.res
            anchors.append((cx, cy, area, h * a.res, w * a.res,
                            float(zmin[sl][m].min()), float(zmax[sl][m].max())))
    anchors.sort(key=lambda t: (round(t[1], 1), t[0]))

    with open(a.out, "w") as f:
        f.write("# 柱子锚点（从全局地图自动提取，map 系）\n")
        f.write("# 每行: [x, y, footprint_m2, 长_m, 宽_m, z_min, z_max]\n")
        f.write("# 现场核对：等距排列的一串才是建筑柱，贴着货架的可能是货架立柱。\n")
        f.write("column_anchors:\n")
        for c in anchors:
            f.write("  - [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n" % c)
    print("提取 %d 个柱状锚点 → %s" % (len(anchors), a.out))
    print("%7s %7s %7s %6s %6s %13s" % ("x", "y", "面积", "宽", "长", "z范围"))
    for c in anchors[:40]:
        print("%7.1f %7.1f %7.2f %6.2f %6.2f  %5.1f…%5.1f" % (
            c[0], c[1], c[2], c[4], c[3], c[5], c[6]))


if __name__ == "__main__":
    main()
