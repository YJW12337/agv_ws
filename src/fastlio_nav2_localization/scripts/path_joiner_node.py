#!/usr/bin/env python3
# ============================================================================
# path_joiner_node.py — 把多条录制路径按顺序拼成一条完整路径
#
# 输入: 按顺序排列的路径文件 (path_recorder / map_path_editor 格式)
# 输出: 一条拼接好的路径 — 写到 YAML (path_loader / waypoint_docking 直接能读),
#       同时发布到 ~/joined_path (latched) 供 RViz 查看
#
# 用法:
#   # 位置参数 = 路径文件, 按顺序
#   ros2 run fastlio_nav2_localization path_joiner_node.py \
#     a.yaml b.yaml c.yaml -o joined.yaml
#
#   # 用参数 (参数名是 path_files, 字符串数组)
#   ros2 run fastlio_nav2_localization path_joiner_node.py --ros-args \
#     -p path_files:="['a.yaml','b.yaml']" -p output_file:=joined.yaml
#
# 拼接方式 join_mode:
#   auto      (默认) 全是 map 坐标 → none; 含 odom (每次都可能是不同世界帧) → chained
#             注: 同一次 FAST-LIO 运行里录的两个 odom 文件本来就同帧, 这时用 none
#   none      坐标直接用, 只按顺序接上 —— 适用于都是 map 坐标, 或同一次 odom 运行录的
#   translate 只平移: 第 i 段的起点平移到第 i-1 段的终点, 朝向不变
#   chained   位姿对齐: 第 i 段起点的 (x,y,yaw) 贴到第 i-1 段终点的 (x,y,yaw)
#             —— 适用于不同次 FAST-LIO 运行录的 odom 路径 (两次的 odom 原点和
#                初始朝向都不同, 只平移会留下一段歪掉的分支)
#
#   # 已经有一个节点在跑时, 用服务重拼 (可换顺序 / 换输出路径, 不用重启):
#   ros2 service call /path_joiner/join_to fastlio_nav2_localization/srv/JoinPaths \
#     "{path_files: ['c.yaml','a.yaml','b.yaml'], output_file: '/tmp/joined.yaml'}"
#
#   # 只校验顺序不写文件:
#   ros2 service call /path_joiner/join_to fastlio_nav2_localization/srv/JoinPaths \
#     "{path_files: [...], dry_run: true}"
#
# 停靠点 (可选): 每段可以带一张 waypoint_docking 的停靠点表, 按段顺序合并,
# 并对该段施加与路径完全相同的刚体变换 (chained/translate 时会跟着一起搬):
#   ros2 run fastlio_nav2_localization path_joiner_node.py \
#     a.yaml b.yaml c.yaml \
#     --dock a_dock.yaml --dock b_dock.yaml --dock '' \
#     -o joined.yaml --dock-out joined_dock_points.yaml
#   # --dock 按顺序对应位置参数; '' = 该段没有停靠点表 (占位不能省)
#   # 服务形式: dock_points_files: ['a_dock.yaml','b_dock.yaml','']
#
# 说明:
#   - 每段内部形状原样保留, 只在接缝处做一次刚体变换 (不重采样、不平滑).
#   - 接缝处若两点重合 (<min_point_gap), 去掉重复的那个点.
#   - 时间戳按段接续 (上一段末点 → 本段首点), 方便回放日志对时间.
#   - 服务 ~/join      按当前参数重跑一次 (Trigger, 输出到参数 output_file).
#   - 服务 ~/join_to   带参数重跑: path_files / output_file / join_mode / dry_run /
#                      dock_points_files / dock_points_output,
#                      响应里返回实际写入路径、每段顺序、接缝间隙、停靠点表路径.
#   - 顺序 = path_files 的数组顺序, 不按文件名排序. none 模式下用接缝间隙校验:
#     间隙明显不为 0 说明段与段接不上 (顺序错、或缺段).
#   - 输出的停靠点表里 route_file 指向拼接后的路径, waypoint_docking 用
#     points_file:=<合并后的停靠点表> 就能把路线和停靠点一起加载.
# ============================================================================

import math
import os
import sys
from datetime import datetime

import yaml

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path

try:
    from fastlio_nav2_localization.srv import JoinPaths
except ImportError:  # 还没 colcon build (新 srv 未生成) → 退化成只有 ~/join
    JoinPaths = None


# ---------------- 工具 ----------------
def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def _norm(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def se2_compose(a, b):
    """a ∘ b: 先 b 后 a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1],
            a[1] + s * b[0] + c * b[1],
            _norm(a[2] + b[2]))


def se2_inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]),
            -(-s * a[0] + c * a[1]),
            _norm(-a[2]))


def load_path(filepath: str) -> dict:
    """读 path_recorder 格式的 YAML → {global_frame, robot_frame, points}."""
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

    pts = []
    for entry in raw:
        x, y, yaw = float(entry[0]), float(entry[1]), float(entry[2])
        t = float(entry[3]) if len(entry) > 3 else 0.0
        pts.append((x, y, yaw, t))

    return {
        "file": filepath,
        "global_frame": params.get("global_frame", "map"),
        "robot_frame": params.get("robot_frame", "base_link"),
        "points": pts,
    }


def load_dock_points(filepath: str) -> dict:
    """读 waypoint_docking 的停靠点表 → {global_frame, default_stay, points}."""
    with open(filepath, "r") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError("顶层不是 mapping")

    params = None
    for value in data.values():
        if isinstance(value, dict) and "ros__parameters" in value:
            params = value["ros__parameters"]
            break
    if params is None:
        raise ValueError("缺少 ros__parameters")

    default_stay = float(params.get("default_stay_sec", 5.0))
    pts = []
    for entry in params.get("dock_points", []) or []:
        if len(entry) < 3:
            continue
        stay = float(entry[3]) if len(entry) > 3 else default_stay
        pts.append((float(entry[0]), float(entry[1]), float(entry[2]), stay))

    return {
        "file": filepath,
        "global_frame": params.get("global_frame", "map"),
        "default_stay": default_stay,
        "points": pts,
    }


class PathJoiner(Node):
    def __init__(self, overrides=None):
        super().__init__("path_joiner", parameter_overrides=overrides or [])

        self.declare_parameter("path_files", [""])
        self.declare_parameter("output_file", "")
        self.declare_parameter("join_mode", "auto")   # auto/none/translate/chained
        self.declare_parameter("min_point_gap", 0.05)
        self.declare_parameter("publish_path", True)
        # 每段的停靠点表 (与 path_files 一一对应, "" = 该段没有); 以及合并后的输出路径
        self.declare_parameter("dock_points_files", [""])
        self.declare_parameter("dock_points_output", "")

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._path_pub = self.create_publisher(Path, "~/joined_path", qos)
        self._srv = self.create_service(Trigger, "~/join", self._join_cb)
        if JoinPaths is not None:
            self._srv_to = self.create_service(JoinPaths, "~/join_to", self._join_to_cb)
        else:
            self._srv_to = None
            self.get_logger().warn(
                "⚠️ 未找到 JoinPaths 接口 — 需要 colcon build 后才能用 ~/join_to,"
                " 现在只有 ~/join (按参数拼接)")

        self._joined = None
        self._run(initial=True)

    # ---------------- 主流程 ----------------
    def _join_cb(self, _req, res):
        ok, msg, _result = self._run(initial=False)
        res.success = ok
        res.message = msg
        return res

    def _join_to_cb(self, req, res):
        """按请求里的顺序/输出路径重拼一次; dry_run 只校验不落盘."""
        files = [str(f) for f in req.path_files if str(f)]
        out = req.output_file.strip()
        mode = req.join_mode.strip().lower()
        dock_files = list(req.dock_points_files)
        dock_out = req.dock_points_output.strip()
        ok, msg, result = self._run(
            initial=False,
            files=files or None,
            out=out or None,
            mode=mode or None,
            dry_run=bool(req.dry_run),
            dock_files=dock_files or None,
            dock_out=dock_out or None,
        )
        res.success = ok
        res.message = msg
        result = result or {}
        res.output_file = result.get("output_file", "")
        res.point_count = int(result.get("point_count", 0))
        res.total_length_m = float(result.get("total_length_m", 0.0))
        res.segments = list(result.get("segments", []))
        res.max_seam_gap_m = float(result.get("max_seam_gap_m", 0.0))
        res.dock_points_file = result.get("dock_points_file", "")
        res.dock_points_count = int(result.get("dock_points_count", 0))
        res.dock_segments = list(result.get("dock_segments", []))
        return res

    def _run(self, initial: bool, files=None, out=None, mode=None,
             dry_run=False, dock_files=None, dock_out=None) -> tuple:
        try:
            joined, info = self._build(files=files, mode=mode,
                                       dock_files=dock_files)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"❌ 拼接失败: {e}")
            return False, f"拼接失败: {e}", None

        out_path = "" if dry_run else self._write_yaml(joined, info, out)
        dock_path = ""
        if not dry_run and info["dock_points"]:
            dock_path = self._write_dock_yaml(info, out_path, dock_out)
        if not dry_run:
            self._joined = joined
            if self.get_parameter("publish_path").value:
                self._publish(joined)

        head = (f"{'校验' if dry_run else '拼接'}完成: "
                f"{len(info['segments'])} 段 → {len(joined['points'])} 点, "
                f"{info['total_len']:.1f} m, mode={info['mode']}, "
                f"frame={joined['global_frame']}, 最大接缝间隙 {info['max_seam_gap']:.2f}m")
        if out_path:
            head += f", 文件={out_path}"
        if info["dock_points"]:
            head += f", 停靠点 {len(info['dock_points'])} 个"
            if dock_path:
                head += f" → {dock_path}"
        lines = [head] + info["segment_lines"]
        if info["dock_lines"]:
            lines.append("停靠点表:")
            lines += ["  " + l for l in info["dock_lines"]]
        report = "\n".join(lines)
        self.get_logger().info("✅ " + report.replace("\n", "\n   "))
        return True, report, {
            "output_file": out_path,
            "point_count": len(joined["points"]),
            "total_length_m": info["total_len"],
            "segments": info["segment_lines"],
            "max_seam_gap_m": info["max_seam_gap"],
            "dock_points_file": dock_path,
            "dock_points_count": len(info["dock_points"]),
            "dock_segments": info["dock_lines"],
        }

    def _build(self, files=None, mode=None, dock_files=None):
        if files is None:
            files = [str(f) for f in self.get_parameter("path_files").value if str(f)]
        files = [os.path.expanduser(str(f)) for f in files]
        if dock_files is None:
            # 参数默认值是 [""] (等于没配); 除此之外空字符串是"该段没有停靠点表"的
            # 占位, 必须原样保留才能和 path_files 一一对应。
            dock_files = [str(f) for f in self.get_parameter("dock_points_files").value]
            if len(dock_files) == 1 and not dock_files[0].strip():
                dock_files = []
        if len(files) < 2:
            raise ValueError(f"至少需要 2 个路径文件 (当前 {len(files)})")

        segs = []
        for f in files:
            if not os.path.isfile(f):
                raise ValueError(f"文件不存在: {f}")
            segs.append(load_path(f))
            d = segs[-1]
            self.get_logger().info(
                f"📂 [{len(segs)}] {f} — {len(d['points'])} 点, "
                f"frame={d['global_frame']}")

        frames = {s["global_frame"] for s in segs}
        mode = str(mode or self.get_parameter("join_mode").value).lower()
        if mode == "auto":
            # map 是持久全局坐标系 → 坐标可直接用; odom 是每次开机新建的世界帧,
            # 两个 odom 文件同名不等于同一坐标系 → 默认按位姿对齐拼接.
            if len(frames) == 1 and "odom" not in frames:
                mode = "none"
            else:
                mode = "chained"
                if len(frames) == 1:
                    self.get_logger().warn(
                        "⚠️ auto: 输入都是 odom 坐标 — 若是同一次 FAST-LIO 运行录的, "
                        "用 join_mode:=none 才能保留真实相对位置; 现在按位姿对齐拼接.")
            self.get_logger().info(f"join_mode=auto → {mode}")
        if mode not in ("none", "translate", "chained"):
            raise ValueError(f"未知 join_mode='{mode}'")
        if mode == "none" and len(frames) > 1:
            self.get_logger().warn(
                f"⚠️ join_mode=none 但各段坐标系不一致 {sorted(frames)}，"
                "拼出来的形状不可信 (应该用 chained)")

        gap = float(self.get_parameter("min_point_gap").value)
        out = list(segs[0]["points"])
        log = []
        # 每段一行, 供服务响应回显「实际拼接顺序」; 接缝间隙是写进最终路径的真实跳变
        segment_lines = []
        seam_gaps = []
        # 每段自己 → 最终帧的刚体变换 (第 0 段恒等)。停靠点必须跟路径用同一个 T,
        # 否则 chained/translate 拼接后停靠点还停在原段坐标系里, 会被映射到错误的路线点。
        seg_T = [(0.0, 0.0, 0.0)]

        first = segs[0]["points"]
        segment_lines.append(
            f"1. {os.path.basename(segs[0]['file'])} ({len(first)}点) "
            f"起({first[0][0]:.2f},{first[0][1]:.2f}) "
            f"终({first[-1][0]:.2f},{first[-1][1]:.2f})")

        for i in range(1, len(segs)):
            pts = list(segs[i]["points"])
            prev_end = out[-1]
            start = pts[0]

            if mode == "chained":
                T = se2_compose(prev_end[:3], se2_inverse(start[:3]))
                pts = [(*se2_compose(T, p[:3]), p[3]) for p in pts]
                note = f"位姿对齐 平移 {math.hypot(T[0], T[1]):.2f}m 航向 {math.degrees(T[2]):.1f}°"
            elif mode == "translate":
                dx = prev_end[0] - start[0]
                dy = prev_end[1] - start[1]
                T = (dx, dy, 0.0)
                pts = [(p[0] + dx, p[1] + dy, p[2], p[3]) for p in pts]
                note = f"平移 {math.hypot(dx, dy):.2f}m (朝向不变)"
            else:
                T = (0.0, 0.0, 0.0)
                dx = pts[0][0] - prev_end[0]
                dy = pts[0][1] - prev_end[1]
                note = f"原样接上 (接缝间隙 {math.hypot(dx, dy):.2f}m)"
            seg_T.append(T)

            # 变换后仍存在的间隙: 平移/位姿对齐应为 0; none 模式就是真实的段间跳变
            seam = math.hypot(pts[0][0] - out[-1][0], pts[0][1] - out[-1][1])
            seam_gaps.append(seam)

            # 时间戳接续
            if prev_end[3] > 0.0 and pts[0][3] > 0.0:
                off = prev_end[3] - pts[0][3]
                pts = [(p[0], p[1], p[2], p[3] + off) for p in pts]

            # 接缝去重
            if math.hypot(pts[0][0] - out[-1][0], pts[0][1] - out[-1][1]) < gap:
                pts = pts[1:]

            out.extend(pts)
            log.append(f"第 {i + 1} 段: {note}, 接缝后共 {len(out)} 点")
            self.get_logger().info(f"🔗 {log[-1]}")
            segment_lines.append(
                f"{i + 1}. {os.path.basename(segs[i]['file'])} "
                f"({len(segs[i]['points'])}点) "
                f"起({pts[0][0]:.2f},{pts[0][1]:.2f}) "
                f"终({pts[-1][0]:.2f},{pts[-1][1]:.2f}) "
                f"接缝={seam:.2f}m [{note}]")

        total_len = sum(math.hypot(out[j][0] - out[j - 1][0], out[j][1] - out[j - 1][1])
                        for j in range(1, len(out)))
        joined = {
            "global_frame": segs[0]["global_frame"],
            "robot_frame": segs[0]["robot_frame"],
            "points": out,
        }
        info = {
            "mode": mode,
            "frames": sorted(frames),
            "segments": [s["file"] for s in segs],
            "segment_notes": log,
            "segment_lines": segment_lines,
            "max_seam_gap": max(seam_gaps) if seam_gaps else 0.0,
            "total_len": total_len,
            "global_frame": segs[0]["global_frame"],
        }
        self._merge_dock_points(info, segs, seg_T, dock_files)
        return joined, info

    # ---------------- 停靠点合并 ----------------
    def _merge_dock_points(self, info, segs, seg_T, dock_files):
        """把各段的停靠点表按段顺序接起来, 并对每段施加与路径相同的 T.

        接缝处 (上一段终点 == 下一段起点) 会出现两个相邻的重复停靠点, 这里不删:
        waypoint_docking 加载时按 merge_dock_dist 合并相邻点并保留先出现的那个,
        先用它的"到达朝向"参与到达判定正合适。这里只做坐标变换和排序。
        """
        info["dock_points"] = []
        info["dock_lines"] = []
        info["default_stay"] = 5.0
        if not dock_files:
            return                   # 没要求合并停靠点

        if len(dock_files) != len(segs):
            raise ValueError(
                f"dock_points_files 必须与 path_files 一一对应 "
                f"({len(dock_files)} != {len(segs)}); 该段没有停靠点表就传空字符串")

        for i, df in enumerate(dock_files):
            df = str(df).strip()
            if not df:
                info["dock_lines"].append(f"{i + 1}. (无停靠点表)")
                continue
            df = os.path.expanduser(df)
            if not os.path.isfile(df):
                raise ValueError(f"停靠点表不存在: {df}")
            d = load_dock_points(df)
            if d["global_frame"] != segs[i]["global_frame"]:
                self.get_logger().warn(
                    f"⚠️ 第 {i + 1} 段停靠点表 frame={d['global_frame']} 与路径 "
                    f"frame={segs[i]['global_frame']} 不一致, 按同一变换处理 (可能错位)")
            T = seg_T[i]
            pts = [(*se2_compose(T, p[:3]), p[3]) for p in d["points"]]
            info["dock_points"].extend(pts)
            info["default_stay"] = d["default_stay"]
            info["dock_lines"].append(
                f"{i + 1}. {os.path.basename(df)} ({len(d['points'])}点) → "
                f"合并后 {len(info['dock_points'])} 点")
            self.get_logger().info(f"📍 {info['dock_lines'][-1]}")

    def _write_dock_yaml(self, info, route_path, out=None) -> str:
        """写合并后的停靠点表; route_file 指到拼接后的路径, 加载时能连带读路线."""
        if not info["dock_points"]:
            return ""
        default = (os.path.splitext(route_path)[0] + "_dock_points.yaml"
                   if route_path else "")
        path = str(out or self.get_parameter("dock_points_output").value) or default
        if not path:
            return ""
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        route_abs = os.path.abspath(route_path) if route_path else ""

        # waypoint_docking 的加载器是逐行扫 "[" "]" 的, 注释里带的方括号会被误当成
        # 停靠点行 (虽然解析不出 3 个数会被跳过, 但没必要给解析器留坑) → 换成全角
        def _c(s: str) -> str:
            return s.replace("[", "【").replace("]", "】")

        with open(path, "w") as f:
            f.write("# 停靠点列表 — 由 path_joiner_node 合并各段停靠点生成\n")
            f.write(f"# 拼接方式: {info['mode']}\n")
            for line in info["segment_lines"]:
                f.write(f"#   {_c(line)}\n")
            for line in info["dock_lines"]:
                f.write(f"#   停靠点来源 {_c(line)}\n")
            f.write(f"# 停靠点数: {len(info['dock_points'])}\n")
            f.write("# 格式: [x, y, yaw, stay_sec]\n\n")
            f.write("waypoint_docking:\n")
            f.write("  ros__parameters:\n")
            f.write(f"    global_frame: \"{info.get('global_frame', 'map')}\"\n")
            f.write(f"    default_stay_sec: {info['default_stay']:.1f}\n")
            if route_abs:
                f.write(f"    route_file: \"{route_abs}\"\n")
            f.write("    dock_points:\n")
            for p in info["dock_points"]:
                f.write(f"      - [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}, {p[3]:.1f}]\n")

        self.get_logger().info(
            f"📁 已写入停靠点表: {path} ({len(info['dock_points'])} 点)")
        return path

    # ---------------- 输出 ----------------
    def _default_output(self, info) -> str:
        first = info["segments"][0]
        d = os.path.dirname(os.path.abspath(first))
        ts = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        return os.path.join(d, f"joined_path_{ts}.yaml")

    def _write_yaml(self, joined, info, out=None) -> str:
        path = str(out or self.get_parameter("output_file").value) or self._default_output(info)
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)

        with open(path, "w") as f:
            f.write("# 拼接路径 — 由 path_joiner_node 生成\n")
            f.write(f"# 连接方式: {info['mode']} (各段坐标系: {', '.join(info['frames'])})\n")
            for j, seg in enumerate(info["segments"], 1):
                f.write(f"#   第 {j} 段: {seg}\n")
            for line in info["segment_lines"]:
                f.write(f"#   {line}\n")
            f.write(f"# 顶点数: {len(joined['points'])}\n")
            f.write(f"# 总长度: {info['total_len']:.2f} m\n")
            f.write("# 格式: [x, y, yaw, timestamp_sec]\n\n")
            f.write("/* path_recorder */:\n")
            f.write("  ros__parameters:\n")
            f.write(f"    global_frame: \"{joined['global_frame']}\"\n")
            f.write(f"    robot_frame: \"{joined['robot_frame']}\"\n")
            f.write("    recorded_path:\n")
            for p in joined["points"]:
                f.write(f"      - [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}, {p[3]:.6f}]\n")

        self.get_logger().info(f"📁 已写入: {path} ({len(joined['points'])} 点)")
        return path

    def _publish(self, joined):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = joined["global_frame"]
        for x, y, yaw, _t in joined["points"]:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation = yaw_to_quat(yaw)
            msg.poses.append(ps)
        self._path_pub.publish(msg)


def _parse_argv(argv):
    """位置参数 = 路径文件; -o/--out 输出文件; --mode 拼接方式; --gap 接缝去重距离;
    --dock 每段的停靠点表 (可重复, 顺序对应路径文件, 用 "" 占位); --dock-out 输出路径."""
    files, out, mode, gap = [], "", "", None
    docks, dock_out = [], ""
    i = 0
    while i < len(argv):
        a = argv[i]
        if a in ("-o", "--out") and i + 1 < len(argv):
            out = argv[i + 1]
            i += 2
        elif a == "--mode" and i + 1 < len(argv):
            mode = argv[i + 1]
            i += 2
        elif a == "--gap" and i + 1 < len(argv):
            gap = float(argv[i + 1])
            i += 2
        elif a == "--dock" and i + 1 < len(argv):
            docks.append(argv[i + 1])
            i += 2
        elif a in ("--dock-out", "--dock_out") and i + 1 < len(argv):
            dock_out = argv[i + 1]
            i += 2
        else:
            files.append(a)
            i += 1
    return files, out, mode, gap, docks, dock_out


def main():
    from rclpy.utilities import remove_ros_args

    args = remove_ros_args(sys.argv)
    files, out, mode, gap, docks, dock_out = _parse_argv(args[1:])

    overrides = []
    if files:
        overrides.append(Parameter("path_files", value=files))
    if out:
        overrides.append(Parameter("output_file", value=out))
    if mode:
        overrides.append(Parameter("join_mode", value=mode))
    if gap is not None:
        overrides.append(Parameter("min_point_gap", value=float(gap)))
    if docks:
        overrides.append(Parameter("dock_points_files", value=docks))
    if dock_out:
        overrides.append(Parameter("dock_points_output", value=dock_out))

    rclpy.init(args=sys.argv)
    node = PathJoiner(overrides)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
