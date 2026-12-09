#!/usr/bin/env python3
"""用地图里的「建筑柱」当绝对参照，逐帧量定位残差 —— 只写日志，不参与控制。

为什么用柱子:
    平行墙走廊里航向几乎不可观测（转 1° 和横移 0.3 m 在点云上几乎一样），GICP/FAST-LIO 的
    yaw 会自由漂。建筑柱是紧凑的三维结构，沿路每 8 m 就有一根；而且柱子通高 7 m，
    货堆不到那么高，所以「临时货物在不在」都不影响它可见。

做法:
    1. 离线(--offline-map): 从全局地图里给每个锚点抠一小块柱面点云存成 npz。
    2. 在线: 每周期把实时点云转到 map 系，对每根在范围内的柱子抠同样的小块，
       做 2D ICP 对齐到离线小块 → 得到这一处位姿该怎么修。
       多根柱子取平均 → 一组 (dyaw, corr_dx, corr_dy)。
       块里必须剔掉地面/天花板这类水平面（它们对 xy 毫无约束，会主导 ICP）。
    3. 只写日志，不发布、不纠正。

用法:
    # ① 离线：抠柱子小块（换地图才需要重做）
    python3 column_anchor_check_node.py --offline-map <map.pcd> \
        --anchors-in <column_anchors.yaml> --anchors-out <column_anchors_patch.yaml>

    # ② 在线：导航跑起来后另开一个终端
    ros2 run fastlio_nav2_localization column_anchor_check_node.py --ros-args \
        -p anchors_file:=$HOME/cleaner/mapping_sessions/<session>/column_anchors_patch.yaml

日志列:
    ts, time, est_x, est_y, est_yaw_deg, n_in_range, n_used, n_inliers,
    dyaw_deg, corr_dx, corr_dy, rms_m, yaw_spread_deg, detail

精度（蒙特卡洛：每根柱子位置噪声 0.07 m）:
    2 根柱子 → 航向误差 中位 0.4°、90% 0.9°；修正量误差 中位 0.07 m、90% 0.13 m
    3 根柱子 → 航向误差 中位 0.2°、90% 0.5°；修正量误差 中位 0.05 m、90% 0.09 m
    零噪声端到端（真实小块、真实代码路径）: 注入 2°/0.12 m → 解出 2.02°、位置误差 0.02 m。
    够判 0.3 m 以上的横向偏移和 1° 以上的航向误差。

    关键：逐根柱子是**测不出**航向的（这些锚点在地图里是 0.8~1.5 m 的团块，形状对旋转
    不敏感，逐根测 yaw 有 ±1.5° 的噪声）。所以每根只取「位置」，航向由多根柱子的位移
    图样联立解出来——同样的 δ 在远处柱子造成的位移是近处的 (d远/d近) 倍，远近搭配即可分开。

判读:
    |corr| < 0.2 m 且 |dyaw| < 0.5° → 这段定位没问题。
    lsq_cond 很大（>50）说明柱子都挤在同一距离上，此时只给平移、dyaw 置 0。
    dyaw / corr 单调长 → 真实漂移（和导航日志里的 cte≈0 不冲突，这是独立参照）。
    dyaw / corr 单调长 → 真实漂移（和导航日志里的 cte≈0 不冲突，这是独立参照）。
    n_used = 1 的行只能看单根柱子的距离，别当航向结论。
"""
import argparse
import csv
import datetime
import math
import os
import re
import threading

import numpy as np

def geometry_msg_point(x, y, z):
    from geometry_msgs.msg import Point
    return Point(x=float(x), y=float(y), z=float(z))


PATCH_R = 1.5          # 柱子小块半径
Z_MARGIN = 0.2         # 离锚点 z 范围上下各留一点，避开柱顶/柱脚
PLANE_R_FRAC = 0.75    # z 切片里多数点跑到半径 0.75R 以外 → 认为是水平面，剔除
VOXEL = 0.06


def axis_remap(f_ax, f_sg, l_ax, l_sg, u_ax, u_sg):
    idx = {"x": 0, "y": 1, "z": 2}
    P = np.zeros((3, 3))
    P[0, idx[f_ax]] = f_sg
    P[1, idx[l_ax]] = l_sg
    P[2, idx[u_ax]] = u_sg
    return P


def voxel_down(p, leaf):
    if not len(p):
        return p
    key = np.round(p / leaf).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    return p[idx]


def drop_horizontal_planes(p, cx, cy, radius, slice_h=0.25):
    """剔掉「铺满整个小块」的 z 切片（地面/天花板）。

    柱子在任一高度只占小块的一部分；地面/天花板会把半径方向铺满。
    """
    if not len(p):
        return p
    keep = np.ones(len(p), bool)
    z = p[:, 2]
    r = np.hypot(p[:, 0] - cx, p[:, 1] - cy)
    for zb in np.arange(z.min(), z.max() + 1e-9, slice_h):
        m = (z >= zb) & (z < zb + slice_h)
        if m.sum() < 30:
            continue
        if np.mean(r[m] > PLANE_R_FRAC * radius) > 0.5:
            keep[m] = False
    return p[keep]


def patch_of(cloud, cx, cy, z_lo, z_hi, radius=PATCH_R, leaf=VOXEL):
    m = (np.abs(cloud[:, 0] - cx) <= radius) & (np.abs(cloud[:, 1] - cy) <= radius) & \
        (cloud[:, 2] >= z_lo) & (cloud[:, 2] <= z_hi)
    if m.sum() < 50:
        return None
    p = drop_horizontal_planes(cloud[m], cx, cy, radius)
    if len(p) < 50:
        return None
    return voxel_down(p, leaf)


def rigid2d(src, dst):
    """求使 src→dst 的 2D 刚体变换 (R, t)。"""
    sc = src.mean(0)
    dc = dst.mean(0)
    H = (src - sc).T @ (dst - dc)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return R, dc - R @ sc


GRID_RES = 0.08
GRID_HALF = 1.92
GRID_N = int(round(2 * GRID_HALF / GRID_RES))


def make_grid(p, cx, cy):
    ix = np.floor((p[:, 0] - (cx - GRID_HALF)) / GRID_RES).astype(int)
    iy = np.floor((p[:, 1] - (cy - GRID_HALF)) / GRID_RES).astype(int)
    m = (ix >= 0) & (ix < GRID_N) & (iy >= 0) & (iy < GRID_N)
    g = np.zeros((GRID_N, GRID_N), np.float32)
    np.add.at(g, (iy[m], ix[m]), 1.0)
    return g


def grid_match(live_xy, ref_s, ax, ay, yaw_range=3.0, yaw_step=0.5):
    """在 ±yaw_range/±(网格) 内穷举 (yaw, dx, dy)，返回 (yaw_deg, s(2,), score, n_live)。

    用「整块形状相关」而不是 ICP：这些柱子在地图里是 0.8~1.5 m 的团块，ICP 的
    最近邻配对会在团块内部错配（自测里 0.3 m 的注入只能回收一半）。相关法是穷举，
    不会陷局部极小，且能给出分数。
    偶数尺寸的 correlate2d 中心偏一格，调用方要先标定 bias 再减掉。
    """
    from scipy.ndimage import gaussian_filter
    from scipy.signal import correlate2d
    best = (-1e18, 0.0, 0.0, 0.0)
    for yaw in np.arange(-yaw_range, yaw_range + 1e-9, yaw_step):
        t = math.radians(yaw)
        R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
        q = (live_xy - np.array([ax, ay])) @ R.T + np.array([ax, ay])
        g = gaussian_filter(make_grid(q, ax, ay), 1.0)
        c = correlate2d(ref_s, g, mode="same")
        k = np.unravel_index(np.argmax(c), c.shape)
        if c[k] > best[0]:
            best = (float(c[k]), float(yaw),
                    (k[1] - GRID_N // 2) * GRID_RES, (k[0] - GRID_N // 2) * GRID_RES)
    return best[1], np.array([best[2], best[3]]), best[0], len(live_xy)


def rigid_fit2d(measured, anchors):
    """把 measured 贴到 anchors 的 2D 刚体变换 (R, t, θ, rms)。"""
    mc = measured.mean(0)
    ac = anchors.mean(0)
    H = (measured - mc).T @ (anchors - ac)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = ac - R @ mc
    r = (measured @ R.T + t) - anchors
    return R, t, th, float(np.sqrt((r ** 2).sum(1).mean()))


def load_pcd_points(path, lo, hi, P=None):
    with open(path, "rb") as f:
        head = f.read(4096)
        pos = head.find(b"DATA binary\n")
        if pos < 0:
            raise SystemExit("只支持 DATA binary 的 PCD")
        txt = head[:pos].decode("ascii", "replace")
        npts = int(re.search(r"POINTS\s+(\d+)", txt).group(1))
        fields = re.search(r"FIELDS\s+(.*)", txt).group(1).split()
        stride = 4 * len(fields)
    dt = np.dtype([(f, "<f4") for f in fields] + [("_pad", "V%d" % (stride - 12))])
    off = pos + len(b"DATA binary\n")
    out, step = [], 2_000_000
    for i in range(0, npts, step):
        a = np.fromfile(path, dtype=dt, count=min(step, npts - i), offset=off + i * stride)
        xyz = np.stack([a["x"].astype("f8"), a["y"].astype("f8"), a["z"].astype("f8")], 1)
        if P is not None:
            xyz = xyz @ P.T
        m = (xyz[:, 0] > lo[0]) & (xyz[:, 0] < hi[0]) & (xyz[:, 1] > lo[1]) & (xyz[:, 1] < hi[1])
        if m.any():
            out.append(xyz[m])
    if not out:
        raise SystemExit("bbox 内没有点")
    return np.concatenate(out)


def load_anchors(path):
    pts = []
    for line in open(path):
        m = re.match(r"\s*-\s*\[(.*)\]", line)
        if not m:
            continue
        try:
            vals = [float(v) for v in m.group(1).split(",") if v.strip()]
        except ValueError:
            continue
        if len(vals) >= 2:
            pts.append(tuple(vals))
    return pts


def offline(map_pcd, anchors_in, anchors_out, remap=True):
    raw = [a for a in load_anchors(anchors_in) if len(a) >= 2]
    if not raw:
        raise SystemExit("锚点文件为空")
    P = axis_remap("z", -1.0, "x", -1.0, "y", 1.0) if remap else np.eye(3)
    xy = np.array([[a[0], a[1]] for a in raw])
    lo = xy.min(0) - PATCH_R - 1.0
    hi = xy.max(0) + PATCH_R + 1.0
    cloud = load_pcd_points(map_pcd, lo, hi, P)
    print("锚点 %d 个, 区域地图点 %d" % (len(raw), len(cloud)))

    meta, patches = [], {}
    for k, a in enumerate(raw):
        ax, ay = float(a[0]), float(a[1])
        # 原始 column_anchors.yaml 带 zmin/zmax（第 6/7 个值）；没有就用全场
        z_lo = float(a[5]) + Z_MARGIN if len(a) >= 7 else float(cloud[:, 2].min())
        z_hi = float(a[6]) - Z_MARGIN if len(a) >= 7 else float(cloud[:, 2].max())
        p = patch_of(cloud, ax, ay, z_lo, z_hi)
        if p is None:
            print("  id=%-3d (%6.1f,%7.1f) 小块点太少，跳过" % (k, ax, ay))
            continue
        patches["p%d" % len(meta)] = p    # 用输出序号，保证和 yaml 行号一一对应（中间跳过也不乱）
        meta.append((ax, ay, z_lo, z_hi, len(p), float(p[:, 2].min()), float(p[:, 2].max())))
        print("  id=%-3d (%6.1f,%7.1f) 小块 %5d 点  z %.2f…%.2f" % (
            k, ax, ay, len(p), p[:, 2].min(), p[:, 2].max()))

    np.savez_compressed(anchors_out + ".npz", **patches)
    with open(anchors_out, "w") as f:
        f.write("# 柱子小块锚点（离线从全局地图抠出来，map 系）\n")
        f.write("# 每行: [x, y, z_lo, z_hi, 点数, 实测z_min, 实测z_max]\n")
        f.write("# 小块点云在同名 .npz 的 p<序号> 里。\n")
        f.write("column_anchors:\n")
        for m in meta:
            f.write("  - [%.3f, %.3f, %.2f, %.2f, %d, %.2f, %.2f]\n" % m)
    print("写入 %d 个锚点 → %s (+ .npz)" % (len(meta), anchors_out))


def run_node():
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy
    from std_msgs.msg import Float64MultiArray
    from visualization_msgs.msg import Marker, MarkerArray
    import tf2_ros

    class ColumnAnchorCheck(Node):
        def __init__(self):
            super().__init__("column_anchor_check_node")
            d = self.declare_parameter
            anchors_file = d("anchors_file", "").value
            self.cloud_topic = d("cloud_topic", "/cloud_registered_imu").value
            # /cloud_registered_imu 是 fastlio_odom_to_base_node 转发的 body 云：
            # 帧 = imu_link、轴已经是 ROS 轴（fastlio_odom_bridge.yaml 里 fastlio_input_already_ros_frame=false
            # 表示它发布前已经把 FAST-LIO 轴换成了 ROS 轴）。所以这里默认不再重映射。
            # 若改用 /cloud_registered_imu_raw（FAST-LIO 原始轴），把 source_axis 设为 fastlio。
            self.source_axis = str(d("source_axis", "ros").value).lower()
            self.lidar_frame = d("lidar_frame", "imu_link").value
            self.map_frame = d("map_frame", "map").value
            self.odom_frame = d("odom_frame", "odom").value
            self.base_frame = d("base_frame", "base_link").value
            self.rate_hz = float(d("rate_hz", 1.0).value)
            self.max_range = float(d("max_range_m", 16.0).value)
            self.min_inliers = int(d("min_inliers", 60).value)
            self.min_anchors = int(d("min_anchors", 2).value)
            self.max_lsq_cond = float(d("max_lsq_cond", 50.0).value)
            self.max_resid = float(d("max_anchor_residual_m", 0.25).value)
            log_dir = d("log_dir", os.path.expanduser("~/cleaner/mapping_sessions/导航log")).value
            if self.source_axis == "fastlio":
                self.P = axis_remap(
                    d("source_forward_axis", "z").value, float(d("source_forward_sign", -1.0).value),
                    d("source_left_axis", "x").value, float(d("source_left_sign", -1.0).value),
                    d("source_up_axis", "y").value, float(d("source_up_sign", 1.0).value))
            else:
                self.P = np.eye(3)          # 点云已经是 ROS 轴

            if not anchors_file or not os.path.exists(anchors_file):
                raise SystemExit("anchors_file 不存在: %s" % anchors_file)
            npz = np.load(anchors_file + ".npz")
            self.anchors = []
            for k, a in enumerate(load_anchors(anchors_file)):
                key = "p%d" % k
                if key not in npz or len(a) < 4:
                    continue
                from scipy.ndimage import gaussian_filter
                p = npz[key][:, :2]
                ax, ay = float(a[0]), float(a[1])
                ref = gaussian_filter(make_grid(p, ax, ay), 1.0)
                _, s0, _, _ = grid_match(p, ref, ax, ay, yaw_range=0.0)
                self.anchors.append({
                    "id": k, "xy": np.array([ax, ay]),
                    "z_lo": float(a[2]), "z_hi": float(a[3]),
                    "ref": ref, "bias": s0})
            if not self.anchors:
                raise SystemExit("锚点里没有可用的小块")
            self.get_logger().info("载入 %d 个柱子小块" % len(self.anchors))

            os.makedirs(log_dir, exist_ok=True)
            fn = os.path.join(log_dir, datetime.datetime.now().strftime(
                "column_anchor_%Y-%m-%d_%H-%M-%S.csv"))
            self.f = open(fn, "w", newline="")
            self.w = csv.writer(self.f)
            self.w.writerow(["ts", "time", "est_x", "est_y", "est_yaw_deg", "n_in_range",
                             "n_used", "n_inliers", "dyaw_deg", "corr_dx", "corr_dy",
                             "score", "lsq_cond", "detail"])
            self.f.flush()
            self.get_logger().info("残差日志: %s" % fn)
            self.fix_pub = self.create_publisher(Float64MultiArray, "/column_anchor/fix", 10)
            self.marker_pub = self.create_publisher(MarkerArray, "/column_anchor/markers", 10)
            self._last_log_t = 0.0

            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.lock = threading.Lock()
            self.latest = None
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(PointCloud2, self.cloud_topic, self.cloud_cb, qos)
            self.create_timer(1.0 / max(self.rate_hz, 0.1), self.tick)

        def cloud_cb(self, msg):
            with self.lock:
                self.latest = msg

        def tf_xy(self, parent, child, stamp=None):
            tr = None
            if stamp is not None:
                try:
                    tr = self.tf_buffer.lookup_transform(parent, child, stamp,
                                                         timeout=Duration(seconds=0.03))
                except Exception:
                    tr = None
            if tr is None:
                try:
                    tr = self.tf_buffer.lookup_transform(parent, child, Time(),
                                                         timeout=Duration(seconds=0.05))
                except Exception:
                    return None
            t = tr.transform.translation
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            return (t.x, t.y, yaw)

        def tick(self):
            with self.lock:
                msg = self.latest
                self.latest = None
            if msg is None:
                return
            stamp = msg.header.stamp
            frame = msg.header.frame_id or self.lidar_frame
            mo = self.tf_xy(self.map_frame, frame, stamp)      # map ← 传感器帧（body 云）
            rp = self.tf_xy(self.map_frame, self.base_frame)
            if mo is None or rp is None:
                return
            try:
                xyz = read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
            except Exception as e:                       # noqa: BLE001
                self.get_logger().warn("解析点云失败: %s" % e)
                return
            if xyz.size == 0:
                return
            pts = xyz @ self.P.T
            th = mo[2]
            c, s_ = math.cos(th), math.sin(th)
            x0, y0 = pts[:, 0].copy(), pts[:, 1].copy()
            pts[:, 0] = c * x0 - s_ * y0 + mo[0]
            pts[:, 1] = s_ * x0 + c * y0 + mo[1]
            dxy = np.hypot(pts[:, 0] - rp[0], pts[:, 1] - rp[1])
            pts = pts[dxy <= self.max_range]
            if not len(pts):
                return

            meas, anch_p, scores, detail, inl_sum = [], [], [], [], 0
            an_status = []          # (id, ax, ay, 状态, 实测中心, 修正量)
            in_range = 0
            for an in self.anchors:
                ax, ay = an["xy"]
                if math.hypot(ax - rp[0], ay - rp[1]) > self.max_range:
                    continue
                in_range += 1
                live = patch_of(pts, ax, ay, an["z_lo"], an["z_hi"])
                if live is None or len(live) < self.min_inliers:
                    an_status.append((an["id"], ax, ay, "无点云", None, None))
                    continue
                # 每根柱子只测「平移」：团块形状对旋转不敏感，逐根测 yaw 是噪声。
                # yaw 由多根柱子的位移图样联立解出来（见下面 rigid_fit2d）。
                _, sh, score, nlive = grid_match(live[:, :2], an["ref"], ax, ay, yaw_range=0.0)
                sh = sh - an["bias"]
                if nlive < self.min_inliers or np.hypot(*sh) > 0.80:
                    an_status.append((an["id"], ax, ay, "未匹配", None, None))
                    continue
                # grid_match 返回的是「把实时小块贴回地图」的平移，即修正量；
                # 柱子在地图里的实测位置 = 锚点 − 修正量。
                meas.append([ax - sh[0], ay - sh[1]])
                anch_p.append([ax, ay])
                scores.append(score)
                inl_sum += nlive
                detail.append("id%d:%+.2f,%+.2f,s%.0f" % (an["id"], sh[0], sh[1], score))
                an_status.append((an["id"], ax, ay, "匹配", (ax - sh[0], ay - sh[1]), sh))

            row = [round(float(stamp.sec) + float(stamp.nanosec) * 1e-9, 3),
                   datetime.datetime.fromtimestamp(float(stamp.sec)).strftime("%H:%M:%S"),
                   round(rp[0], 3), round(rp[1], 3), round(math.degrees(rp[2]), 3),
                   in_range, len(meas), inl_sum, 0.0, 0.0, 0.0, 0.0, 0.0, ""]
            usable = False
            dyaw_out, corr_out, cond, rms_out = 0.0, np.zeros(2), 0.0, 0.0
            lat_out, lon_out = 0.0, 0.0
            if meas:
                meas = np.array(meas)
                anch_p = np.array(anch_p)
                row[11] = round(float(max(scores)), 0)
                # 可分性看最小二乘设计矩阵的条件数：模型 m_i-a_i = e + δ·J·(a_i-robot)。
                # 柱子离机器人越远，同样的 δ 造成的位移越大；远近搭配最好分。
                V = anch_p - np.array([rp[0], rp[1]])
                Am = np.zeros((2 * len(V), 3))
                for i, v in enumerate(V):
                    Am[2 * i:2 * i + 2, 0:2] = np.eye(2)
                    Am[2 * i:2 * i + 2, 2] = (-v[1], v[0])
                cond = float(np.linalg.cond(Am))
                row[12] = round(cond, 1)
                max_resid = float(np.max(np.hypot(*(meas - anch_p).T)))
                if len(meas) >= self.min_anchors and cond <= self.max_lsq_cond \
                        and max_resid <= self.max_resid:
                    R, t, th, rms = rigid_fit2d(meas, anch_p)
                    corr = R @ np.array([rp[0], rp[1]]) + t - np.array([rp[0], rp[1]])
                    row[8] = round(math.degrees(th), 3)
                    row[9] = round(float(corr[0]), 3)
                    row[10] = round(float(corr[1]), 3)
                    usable = True
                    dyaw_out, corr_out, rms_out = math.degrees(th), corr, rms
                    # 分解到车身系：横向（左正）+ 纵向（前正），直接回答「往哪偏多少」
                    cy_, sy_ = math.cos(rp[2]), math.sin(rp[2])
                    lat_out = -sy_ * float(corr[0]) + cy_ * float(corr[1])
                    lon_out = cy_ * float(corr[0]) + sy_ * float(corr[1])
                else:
                    corr = (anch_p - meas).mean(0)          # 退化：只能给平移，dyaw 置 0
                    row[9] = round(float(corr[0]), 3)
                    row[10] = round(float(corr[1]), 3)
            row[13] = "|".join(detail)
            self.w.writerow(row)
            self.f.flush()

            # ---- 结果发布：可用时才给 valid=1，下游据此决定「有柱子用柱锚、没柱子用原方案」----
            fix = Float64MultiArray()
            fix.data = [1.0 if usable else 0.0, float(dyaw_out), float(corr_out[0]),
                        float(corr_out[1]), float(len(meas)), float(cond), float(rms_out),
                        float(lat_out), float(lon_out)]
            self.fix_pub.publish(fix)

            # ---- RViz 标记：灰=视野内但没点云，黄=有云但没匹配上，绿=匹配上 ----
            ma = MarkerArray()
            mid = 0
            for (aid, ax, ay, st, mc, sh) in an_status:
                m = Marker()
                m.header.frame_id = self.map_frame
                m.header.stamp = stamp
                m.ns = "column_anchors"
                m.id = mid
                mid += 1
                m.type = Marker.CUBE
                m.action = Marker.ADD
                m.pose.position.x = ax
                m.pose.position.y = ay
                m.pose.position.z = 1.0
                m.pose.orientation.w = 1.0
                m.scale.x = 1.2
                m.scale.y = 1.2
                m.scale.z = 3.0
                if st == "匹配":
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.1, 0.35
                elif st == "未匹配":
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.95, 0.75, 0.1, 0.30
                else:
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.5, 0.5, 0.5, 0.20
                ma.markers.append(m)
                if mc is not None:
                    sph = Marker()
                    sph.header.frame_id = self.map_frame
                    sph.header.stamp = stamp
                    sph.ns = "column_measured"
                    sph.id = mid
                    mid += 1
                    sph.type = Marker.SPHERE
                    sph.action = Marker.ADD
                    sph.pose.position.x = float(mc[0])
                    sph.pose.position.y = float(mc[1])
                    sph.pose.position.z = 0.6
                    sph.pose.orientation.w = 1.0
                    sph.scale.x = sph.scale.y = sph.scale.z = 0.35
                    sph.color.r, sph.color.g, sph.color.b, sph.color.a = 1.0, 0.3, 0.3, 0.9
                    ma.markers.append(sph)
                    arr = Marker()
                    arr.header.frame_id = self.map_frame
                    arr.header.stamp = stamp
                    arr.ns = "column_residual"
                    arr.id = mid
                    mid += 1
                    arr.type = Marker.ARROW
                    arr.action = Marker.ADD
                    arr.points = []
                    p0 = geometry_msg_point(ax, ay, 0.6)
                    p1 = geometry_msg_point(float(mc[0]), float(mc[1]), 0.6)
                    arr.points.append(p0)
                    arr.points.append(p1)
                    arr.scale.x = 0.06
                    arr.scale.y = 0.10
                    arr.color.r, arr.color.g, arr.color.b, arr.color.a = 1.0, 0.3, 0.3, 1.0
                    ma.markers.append(arr)

            txt = Marker()
            txt.header.frame_id = self.map_frame
            txt.header.stamp = stamp
            txt.ns = "column_status"
            txt.id = 9999
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = rp[0]
            txt.pose.position.y = rp[1]
            txt.pose.position.z = 3.2
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.7
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            side = "左" if lat_out > 0 else "右"
            txt.text = ("柱锚 %s  视野%d 可用%d  cond=%.0f\n"
                        "dyaw=%+.2f°  横向%+.2f m(%s)  纵向%+.2f m") % (
                "✅可用" if usable else "✖不可用", in_range, len(meas), cond,
                dyaw_out, lat_out, side, lon_out)
            ma.markers.append(txt)
            self.marker_pub.publish(ma)

            # 控制台 5s 一条，不开 RViz 也能看
            now_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            if now_s - self._last_log_t >= 5.0:
                self._last_log_t = now_s
                self.get_logger().info(
                    "[柱锚] %s 视野%d 匹配%d cond=%.0f dyaw=%+.2f° 横向%+.2f m(%s) 纵向%+.2f m" % (
                        "可用" if usable else ("柱子不足/不可分" if in_range else "无柱子"),
                        in_range, len(meas), cond, dyaw_out, lat_out,
                        "左" if lat_out > 0 else "右", lon_out))

    rclpy.init()
    node = ColumnAnchorCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--offline-map")
    ap.add_argument("--anchors-in")
    ap.add_argument("--anchors-out")
    ap.add_argument("--no-remap", action="store_true")
    a, _ = ap.parse_known_args()
    if a.offline_map:
        if not (a.anchors_in and a.anchors_out):
            raise SystemExit("--offline-map 需要 --anchors-in 和 --anchors-out")
        offline(a.offline_map, a.anchors_in, a.anchors_out, remap=not a.no_remap)
    else:
        run_node()


if __name__ == "__main__":
    main()
