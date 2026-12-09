#!/usr/bin/env python3
"""把一个 FAST-LIO 建图 session 的地图和位姿"找平"到水平地面。

背景
----
本项目 FAST-LIO 世界系里 **y 是竖直轴**，x/z 是水平面。如果重力初始化/IMU 有
零点几度的误差，整张地图会相对真实水平面倾斜：起点附近还对得上，越远高度偏得
越多(几百米外可达数米)。本脚本从点云里稳健拟合出地面平面，把它旋到 y=0 平面，
**同时** 对位姿做同一个刚体旋转，保证两者仍然一致。

不改动原 session：所有产物写到 --out-dir。

产出 (--out-dir 下)
-------------------
  poses_optimized.txt        找平后的位姿，列格式与原文件一致
  <map>.pcd                  找平后的点云 (文件名不变，字段不变，只改 x/y/z)
  keyframes -> 原 session 的符号链接
  leveling_report.txt        拟合角度、残差、旋转矩阵，便于复查

用法
----
  level_session_map.py \
      --session-dir ~/cleaner/mapping_sessions/2026-11-04_09-56-46 \
      --out-dir     ~/cleaner/mapping_sessions/2026-11-04_09-56-46_leveled
"""

import argparse
import math
import os
import sys

import numpy as np

# 竖直轴在 FAST-LIO 世界系中的下标 (x=0, y=1, z=2)
UP_INDEX = 1
Y_MIN, Y_MAX, Y_BIN = -6.0, 14.0, 0.05


# --------------------------------------------------------------------------
# PCD 读写
# --------------------------------------------------------------------------
def read_pcd_header(path):
    """返回 (header_lines, n_points, n_floats, data_offset)。只支持 binary。"""
    with open(path, "rb") as f:
        head = b""
        while b"DATA " not in head or len(head) < 200:
            chunk = f.read(8192)
            if not chunk:
                raise RuntimeError(f"无法解析 PCD 头: {path}")
            head += chunk
            if b"DATA binary\n" in head:
                break
    marker = b"DATA binary\n"
    idx = head.find(marker)
    if idx < 0:
        raise RuntimeError(f"只支持 DATA binary 的 PCD: {path}")
    data_offset = idx + len(marker)
    text = head[:idx].decode("ascii", errors="replace")
    lines = text.splitlines()

    n_points = None
    fields = []
    sizes = []
    counts = []
    for line in lines:
        parts = line.split()
        if not parts:
            continue
        key = parts[0].upper()
        if key == "POINTS":
            n_points = int(parts[1])
        elif key == "FIELDS":
            fields = parts[1:]
        elif key == "SIZE":
            sizes = [int(v) for v in parts[1:]]
        elif key == "COUNT":
            counts = [int(v) for v in parts[1:]]
    if n_points is None or not fields:
        raise RuntimeError(f"PCD 头缺 POINTS/FIELDS: {path}")
    if not counts:
        counts = [1] * len(fields)
    if not sizes:
        sizes = [4] * len(fields)
    if any(s != 4 for s in sizes):
        raise RuntimeError(f"只支持 4 字节字段的 PCD: {path}")
    n_floats = sum(counts)

    # x/y/z 在 float 序列中的列号
    col = 0
    xyz_cols = {}
    for name, c in zip(fields, counts):
        if name in ("x", "y", "z") and name not in xyz_cols:
            xyz_cols[name] = col
        col += c
    for axis in ("x", "y", "z"):
        if axis not in xyz_cols:
            raise RuntimeError(f"PCD 缺 {axis} 字段: {path}")
    return head, n_points, n_floats, xyz_cols, data_offset


def iter_point_chunks(path, chunk=1_500_000):
    """按块读出 (n_floats 矩阵)，调用方自行取 x/y/z 列。"""
    head, n_points, n_floats, xyz_cols, off = read_pcd_header(path)
    with open(path, "rb") as f:
        f.seek(off)
        remaining = n_points
        while remaining > 0:
            n = min(chunk, remaining)
            buf = np.fromfile(f, dtype="<f4", count=n * n_floats)
            if buf.size < n * n_floats:
                n = buf.size // n_floats
                if n == 0:
                    break
                buf = buf[: n * n_floats]
            yield buf.reshape(n, n_floats)
            remaining -= n


# --------------------------------------------------------------------------
# 地面平面拟合
# --------------------------------------------------------------------------
def load_pose_positions(path):
    """读位姿文件里的平移，返回 {cell_key: 平均 y} 与原始数组。"""
    xs, ys, zs = [], [], []
    with open(path) as f:
        for line in f:
            if line.lstrip().startswith("#") or not line.strip():
                continue
            v = line.split()
            xs.append(float(v[3]))
            ys.append(float(v[4]))
            zs.append(float(v[5]))
    return np.asarray(xs), np.asarray(ys), np.asarray(zs)


def fit_ground_plane(path, cell=2.0, verbose=True, pose_xyz=None):
    """用网格 y 直方图拟合地面平面，返回 a, b, c (y = a*x + b*z + c)。

    pose_xyz 给出时用"轨迹引导"模式：地面一定在传感器下方 0.1~2.2 m 之内，
    只在这个窗口里找最密的 y 桶。这是必要的 —— 单纯取"最低的密面"会挑到
    墙面/下层楼板，导致拟合平面漂到传感器上方。
    """
    # 固定范围，避免二次扫盘 (地图 161m x 168m，边界留足余量)
    x_lo, x_hi = -60.0, 140.0
    z_lo, z_hi = -160.0, 50.0
    nx = int(math.ceil((x_hi - x_lo) / cell))
    nz = int(math.ceil((z_hi - z_lo) / cell))
    ny = int(math.ceil((Y_MAX - Y_MIN) / Y_BIN))
    total = nx * nz * ny
    hist = np.zeros(total, dtype=np.int64)

    head, n_points, n_floats, cols, _ = read_pcd_header(path)
    cx = cols["x"]
    cy = cols["y"]
    cz = cols["z"]
    for buf in iter_point_chunks(path):
        x = buf[:, cx].astype(np.float32)
        y = buf[:, cy].astype(np.float32)
        z = buf[:, cz].astype(np.float32)
        ix = np.floor((x - x_lo) / cell).astype(np.int32)
        iz = np.floor((z - z_lo) / cell).astype(np.int32)
        iy = np.floor((y - Y_MIN) / Y_BIN).astype(np.int32)
        ok = (ix >= 0) & (ix < nx) & (iz >= 0) & (iz < nz) & (iy >= 0) & (iy < ny)
        if not ok.any():
            continue
        key = ((ix[ok].astype(np.int64) * nz + iz[ok]) * ny + iy[ok].astype(np.int64))
        hist += np.bincount(key, minlength=total)

    hist = hist.reshape(nx * nz, ny)
    cell_counts = hist.sum(axis=1)
    H = hist  # (cells, ny)

    pose_by_cell = {}
    if pose_xyz is not None:
        px, py, pz = pose_xyz
        pkey = ((np.floor((px - x_lo) / cell).astype(np.int64) * nz)
                + np.floor((pz - z_lo) / cell).astype(np.int64))
        for k in np.unique(pkey):
            m = pkey == k
            if 0 <= k < nx * nz:
                pose_by_cell[int(k)] = float(np.mean(py[m]))
        if verbose:
            print(f"  轨迹覆盖 {len(pose_by_cell)} 个网格 (按传感器高度引导找地面)")

    ground_cells = []
    for ci in np.nonzero(cell_counts >= 200)[0]:
        row = H[ci]
        if pose_by_cell:
            py = pose_by_cell.get(int(ci))
            if py is None:
                continue  # 只信轨迹正下方的格子：地面只在这里有把握
            lo_i = int(max(0, math.floor((py - 2.20 - Y_MIN) / Y_BIN)))
            hi_i = int(min(ny, math.ceil((py - 0.10 - Y_MIN) / Y_BIN)))
            if hi_i - lo_i < 3:
                continue
            win = row[lo_i:hi_i]
            if win.max() < 20:
                continue
            iy = lo_i + int(np.argmax(win))
            # 峰值左右各 2 桶做加权平均，避免 5cm 量化抖动
            a_i = max(lo_i, iy - 2)
            b_i = min(hi_i, iy + 3)
            w = row[a_i:b_i].astype(np.float64)
            if w.sum() <= 0:
                continue
            y_floor = Y_MIN + (float(np.dot(np.arange(a_i, b_i), w)) / w.sum() + 0.5) * Y_BIN
        else:
            thresh = max(20, int(0.20 * row.max()))
            idx = np.nonzero(row >= thresh)[0]
            if idx.size == 0:
                continue
            y_floor = Y_MIN + (idx[0] + 0.5) * Y_BIN
        gx = x_lo + ((ci // nz) + 0.5) * cell
        gz = z_lo + ((ci % nz) + 0.5) * cell
        ground_cells.append((gx, gz, y_floor))

    if len(ground_cells) < 30:
        raise RuntimeError(f"地面候选格太少 ({len(ground_cells)})，无法拟合，检查地图是否为空")

    P = np.asarray(ground_cells, dtype=np.float64)
    X, Z, G = P[:, 0], P[:, 1], P[:, 2]
    mask = np.ones(len(P), dtype=bool)
    coef = np.array([0.0, 0.0, float(np.median(G))])
    for it in range(8):
        if mask.sum() < 20:
            break
        A = np.c_[X[mask], Z[mask], np.ones(mask.sum())]
        coef, *_ = np.linalg.lstsq(A, G[mask], rcond=None)
        pred = coef[0] * X + coef[1] * Z + coef[2]
        res = G - pred
        thr = 0.60 if it < 2 else (0.35 if it < 4 else 0.25)
        mask = np.abs(res) < thr
    a, b, c = (float(v) for v in coef)
    res = G[mask] - (a * X[mask] + b * Z[mask] + c)
    out = {
        "a": a, "b": b, "c": c,
        "cells_total": int(len(P)),
        "cells_used": int(mask.sum()),
        "res_std": float(res.std()),
        "res_p90": float(np.percentile(np.abs(res), 90)),
        "tilt_x_deg": math.degrees(math.atan(b)),
        "tilt_z_deg": math.degrees(math.atan(a)),
        "points": n_points,
    }
    out["tilt_total_deg"] = math.degrees(
        math.acos(1.0 / math.sqrt(a * a + 1.0 + b * b)))
    if verbose:
        print(f"[地面拟合] {path}")
        print(f"  点云 {n_points:,}，候选格 {len(P):,}，采用 {mask.sum():,}")
        print(f"  平面 y = {a:+.5f}*x {b:+.5f}*z {c:+.4f}")
        print(f"  倾角: 绕x {out['tilt_x_deg']:+.2f}°, 绕z {out['tilt_z_deg']:+.2f}°, "
              f"合成 {out['tilt_total_deg']:.2f}°")
        print(f"  拟合残差 std {res.std():.3f} m, P90 {out['res_p90']:.3f} m")
    return out


def rotation_leveling_plane(a, b, c):
    """求把平面 y=a*x+b*z+c 旋到 y=const 的最小旋转矩阵。"""
    normal = np.array([-a, 1.0, -b], dtype=np.float64)
    normal /= np.linalg.norm(normal)
    up = np.zeros(3)
    up[UP_INDEX] = 1.0
    v = np.cross(normal, up)
    s = float(np.linalg.norm(v))
    cosang = float(np.dot(normal, up))
    if s < 1e-12:
        return np.eye(3), 0.0
    k = v / s
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    R = np.eye(3) + s * K + (1.0 - cosang) * (K @ K)
    return R, s


def rotation_to_quat_xyzw(R):
    """旋转矩阵 -> 四元数 (x, y, z, w)。"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        S = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * S
        x = (R[2, 1] - R[1, 2]) / S
        y = (R[0, 2] - R[2, 0]) / S
        z = (R[1, 0] - R[0, 1]) / S
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / S
        x = 0.25 * S
        y = (R[0, 1] + R[1, 0]) / S
        z = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / S
        x = (R[0, 1] + R[1, 0]) / S
        y = 0.25 * S
        z = (R[1, 2] + R[2, 1]) / S
    else:
        S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / S
        x = (R[0, 2] + R[2, 0]) / S
        y = (R[1, 2] + R[2, 1]) / S
        z = 0.25 * S
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quat_mul_xyzw(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ])


# --------------------------------------------------------------------------
# 位姿 / 点云旋转
# --------------------------------------------------------------------------
def level_poses(path, out_path, R):
    qR = rotation_to_quat_xyzw(R)
    n = 0
    with open(path) as fin, open(out_path, "w") as fout:
        for line in fin:
            if line.lstrip().startswith("#") or not line.strip():
                fout.write(line)
                continue
            v = line.split()
            # index stamp pcd x y z qx qy qz qw [extras...]
            t = np.array([float(v[3]), float(v[4]), float(v[5])])
            q = np.array([float(v[6]), float(v[7]), float(v[8]), float(v[9])])
            t2 = R @ t
            q2 = quat_mul_xyzw(qR, q)
            q2 /= np.linalg.norm(q2)
            v[3:6] = [f"{t2[0]:.9f}", f"{t2[1]:.9f}", f"{t2[2]:.9f}"]
            v[6:10] = [f"{q2[0]:.12f}", f"{q2[1]:.12f}", f"{q2[2]:.12f}", f"{q2[3]:.12f}"]
            fout.write(" ".join(v) + "\n")
            n += 1
    return n


def level_pcd(path, out_path, R):
    head, n_points, n_floats, cols, off = read_pcd_header(path)
    text = head[:head.find(b"DATA binary\n")].decode("ascii", errors="replace")
    cx, cy, cz = cols["x"], cols["y"], cols["z"]
    written = 0
    with open(path, "rb") as fin, open(out_path, "wb") as fout:
        fout.write(text.encode("ascii"))
        fout.write(b"DATA binary\n")
        fin.seek(off)
        while written < n_points:
            n = min(1_500_000, n_points - written)
            buf = np.fromfile(fin, dtype="<f4", count=n * n_floats)
            if buf.size < n * n_floats:
                n = buf.size // n_floats
                if n == 0:
                    break
                buf = buf[: n * n_floats]
            pts = buf.reshape(n, n_floats)
            xyz = np.stack([pts[:, cx], pts[:, cy], pts[:, cz]], axis=1).astype(np.float64)
            xyz = xyz @ R.T
            pts[:, cx] = xyz[:, 0]
            pts[:, cy] = xyz[:, 1]
            pts[:, cz] = xyz[:, 2]
            pts.astype("<f4").tofile(fout)
            written += n
    return written


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--poses-file", default="poses_optimized.txt")
    ap.add_argument("--extra-poses", default="",
                    help="额外按同一旋转矩阵找平的位姿文件，逗号分隔 "
                         "(例如 poses_raw.txt)，输出到 out-dir 下同名文件")
    ap.add_argument("--ground-map", default="cleaned_corrected_map.pcd",
                    help="用于拟合地面的点云文件 (相对 session_dir)")
    ap.add_argument("--maps", default="cleaned_corrected_map.pcd,red_yellow_removed_map.pcd",
                    help="需要一起旋转的点云，逗号分隔")
    ap.add_argument("--cell", type=float, default=2.0)
    ap.add_argument("--dry-run", action="store_true", help="只拟合、不写文件")
    args = ap.parse_args()

    sdir = os.path.abspath(os.path.expanduser(args.session_dir))
    odir = os.path.abspath(os.path.expanduser(args.out_dir))
    if sdir == odir:
        sys.exit("--out-dir 不能等于 --session-dir (本脚本不覆盖原地图)")

    ground_path = os.path.join(sdir, args.ground_map)
    if not os.path.exists(ground_path):
        sys.exit(f"找不到地面拟合用的点云: {ground_path}")

    poses_in = os.path.join(sdir, args.poses_file)
    pose_xyz = load_pose_positions(poses_in)
    fit = fit_ground_plane(ground_path, cell=args.cell, pose_xyz=pose_xyz)
    R, s = rotation_leveling_plane(fit["a"], fit["b"], fit["c"])
    n = np.array([-fit["a"], 1.0, -fit["b"]], dtype=np.float64)
    n /= np.linalg.norm(n)
    axis = np.cross(n, [0.0, 1.0, 0.0])
    axis_norm = np.linalg.norm(axis)
    axis_text = ("无(已水平)" if axis_norm < 1e-12
                 else np.array2string(axis / axis_norm, precision=4))
    print(f"[旋转] 修正倾角 {fit['tilt_total_deg']:.2f}°，旋转轴 {axis_text}")
    print("[旋转矩阵 R]")
    for row in R:
        print("   " + "  ".join(f"{v:+.6f}" for v in row))

    if args.dry_run:
        print("--dry-run：不写文件")
        return

    os.makedirs(odir, exist_ok=True)

    poses_out = os.path.join(odir, "poses_optimized.txt")
    n_pose = level_poses(poses_in, poses_out, R)
    print(f"[位姿] {n_pose} 帧 -> {poses_out}")

    for name in [p.strip() for p in args.extra_poses.split(",") if p.strip()]:
        src = os.path.join(sdir, name)
        if not os.path.exists(src):
            print(f"[位姿] 跳过 (不存在): {name}")
            continue
        dst = os.path.join(odir, os.path.basename(name))
        n = level_poses(src, dst, R)
        print(f"[位姿] {name}: {n} 帧 -> {dst}")

    for name in [m.strip() for m in args.maps.split(",") if m.strip()]:
        src = os.path.join(sdir, name)
        if not os.path.exists(src):
            print(f"[点云] 跳过 (不存在): {name}")
            continue
        dst = os.path.join(odir, name)
        n = level_pcd(src, dst, R)
        print(f"[点云] {name}: {n:,} 点 -> {dst}")

    # keyframes 用符号链接，避免再拷一份
    kf_src = os.path.join(sdir, "keyframes")
    kf_dst = os.path.join(odir, "keyframes")
    if os.path.isdir(kf_src) and not os.path.exists(kf_dst):
        os.symlink(kf_src, kf_dst)
        print(f"[链接] keyframes -> {kf_src}")

    # 复查：对找平后的点云再拟合一次
    verify = fit_ground_plane(os.path.join(odir, args.ground_map), cell=args.cell,
                              pose_xyz=load_pose_positions(poses_out))

    report = os.path.join(odir, "leveling_report.txt")
    with open(report, "w") as f:
        f.write(f"source_session : {sdir}\n")
        f.write(f"ground_map     : {args.ground_map}\n")
        f.write("\n[修正前]\n")
        f.write(f"  y = {fit['a']:+.6f}*x {fit['b']:+.6f}*z {fit['c']:+.6f}\n")
        f.write(f"  倾角 绕x {fit['tilt_x_deg']:+.3f}°  绕z {fit['tilt_z_deg']:+.3f}°  "
                f"合成 {fit['tilt_total_deg']:.3f}°\n")
        f.write(f"  地面拟合残差 std {fit['res_std']:.4f} m, P90 {fit['res_p90']:.4f} m\n")
        f.write(f"  地面候选格 {fit['cells_used']}/{fit['cells_total']}\n")
        f.write("\n[旋转矩阵 R]  (p_leveled = R * p_fastlio)\n")
        for row in R:
            f.write("  " + "  ".join(f"{v:+.9f}" for v in row) + "\n")
        f.write("\n[修正后]\n")
        f.write(f"  y = {verify['a']:+.6f}*x {verify['b']:+.6f}*z {verify['c']:+.6f}\n")
        f.write(f"  倾角 绕x {verify['tilt_x_deg']:+.3f}°  绕z {verify['tilt_z_deg']:+.3f}°  "
                f"合成 {verify['tilt_total_deg']:.3f}°\n")
        f.write(f"  地面拟合残差 std {verify['res_std']:.4f} m, P90 {verify['res_p90']:.4f} m\n")
    print(f"[报告] {report}")
    print(f"[复查] 找平后残余倾角 {verify['tilt_total_deg']:.2f}°，"
          f"地面残差 std {verify['res_std']:.3f} m")


if __name__ == "__main__":
    main()
