#!/usr/bin/env python3
# ============================================================================
# map_path_editor.py — 在 RViz 地图上点选生成示教路径 + 挑选临时停靠点
#
# 不用开车录制: 直接在 RViz 的地图上按顺序点出路线, 存成 path_recorder 同格式的
# recorded_path YAML; 同时可以把其中任意几个顶点挑出来做停靠点, 存成
# waypoint_docking 同格式的 dock_points YAML. 两个文件都能被现有回放链直接加载。
#
# 使用流程:
#   1. 启动:
#        ros2 launch fastlio_nav2_localization map_path_editor_launch.py
#
#   2. RViz:
#        - Fixed Frame 设为 map
#        - 工具栏 "+" 添加工具 "Publish Point"
#        - 添加 MarkerArray 显示, topic = /map_path_editor/markers
#
#   3. 按顺序在地图上点路线 → 每点一下加一个路径顶点 (绿线即时更新, 蓝点是大顶点)
#      两点间距超过 densify_spacing (默认 5m) 时, 中间自动插入插值点 (小蓝点, 不标序号),
#      所以点稀疏也不用担心: 长直线只点首尾, 存出来的路径点也是每 5m 一个。
#      间距设 0 关掉自动加密, 退回「点几下就是几个点」。
#
#   4. 挑停靠点 (两种方式):
#      a) 停靠模式: 打开后每点一下既加路径点、又标成停靠点
#           ros2 service call /map_path_editor/dock_mode std_srvs/srv/SetBool "{data: true}"
#         ... 点完再关掉 "{data: false}"
#      b) 挑已有点: 用 next / prev 把光标 (黄色高亮) 移到目标点, 再 mark_dock 切换
#           ros2 service call /map_path_editor/next std_srvs/srv/Trigger
#           ros2 service call /map_path_editor/mark_dock std_srvs/srv/Trigger
#
#   5. 存盘:
#        ros2 service call /map_path_editor/save std_srvs/srv/Trigger
#      生成 (在 session 目录下):
#        recorded_path_<ts>.yaml   路线
#        dock_points_<ts>.yaml     停靠点 (带 route_file 指回路线, 没标就不生成)
#
# 其它服务:
#   ~/undo    撤销最后一次点选 (连同它自动插入的加密点一起退)
#   ~/clear   清空
#   ~/status  查看当前点数/停靠点/总长
#
# 也可以载入已有路线来挑停靠点 (不用重画):
#   ros2 run ... map_path_editor.py --ros-args \
#     -p path_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
#     -p dock_indices:="3,7,12"
# ============================================================================

import math
import os
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Path
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray


def timestamp_str():
    return time.strftime("%Y-%m-%d_%H-%M-%S")


def latest_session_dir(root):
    """latest 修改时间的 session 子目录 (跳过 导航log)."""
    latest, latest_mtime = "", 0.0
    try:
        for name in os.listdir(root):
            if name == "导航log":
                continue
            full = os.path.join(root, name)
            if not os.path.isdir(full):
                continue
            mtime = os.path.getmtime(full)
            if mtime > latest_mtime:
                latest, latest_mtime = name, mtime
    except OSError:
        return ""
    return latest


def yaw_to_quat_z_w(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class MapPathEditor(Node):
    def __init__(self):
        super().__init__("map_path_editor")

        # ---- 参数 ----
        self.output_root = os.path.expanduser(
            self.declare_parameter("output_dir", "~/cleaner/mapping_sessions").value)
        self.session_name = self.declare_parameter("session_name", "").value
        self.global_frame = self.declare_parameter("global_frame", "map").value
        self.robot_frame = self.declare_parameter("robot_frame", "base_footprint").value
        self.click_topic = self.declare_parameter("click_topic", "/clicked_point").value
        self.min_dist = float(self.declare_parameter("min_point_distance", 0.10).value)
        # 自动加密间距 (m). 相邻两次点选之间按 <= 这个间距插入插值点; <= 0 关闭.
        self.spacing = float(self.declare_parameter("densify_spacing", 5.0).value)
        self.dock_stay = float(self.declare_parameter("dock_stay_sec", 30.0).value)
        self.default_stay = float(self.declare_parameter("default_stay_sec", 30.0).value)
        path_file = self.declare_parameter("path_file", "").value
        dock_indices = self.declare_parameter("dock_indices", "").value

        # ---- 数据 ----
        self.points = []      # [{x, y, yaw, t, interp}]
        self.docks = {}       # 路径点索引 -> 停靠时长 (s)
        # 每次点选实际新增了几个点 (含自动插入的加密点), 供 undo 整批撤销
        self.click_batch = []
        self.cursor = 0       # 当前选中的路径点 (mark_dock 作用在它上面)
        self.dock_mode = False

        # ---- 发布 ----
        self.marker_pub = self.create_publisher(MarkerArray, "~/markers", 10)
        self.path_pub = self.create_publisher(Path, "~/path", 10)

        # ---- 订阅: RViz Publish Point ----
        self.create_subscription(PointStamped, self.click_topic, self.on_click, 10)

        # ---- 服务 ----
        self.create_service(Trigger, "~/undo", self.on_undo)
        self.create_service(Trigger, "~/clear", self.on_clear)
        self.create_service(Trigger, "~/save", self.on_save)
        self.create_service(Trigger, "~/next", self.on_next)
        self.create_service(Trigger, "~/prev", self.on_prev)
        self.create_service(Trigger, "~/mark_dock", self.on_mark_dock)
        self.create_service(SetBool, "~/dock_mode", self.on_dock_mode)
        self.create_service(Trigger, "~/status", self.on_status)

        # 1 Hz 重发: RViz 后连上来也能看到
        self.create_timer(1.0, self.publish_all)

        # ---- 可选: 载入已有路线 (必须在发布器建好之后, publish_all 会用到) ----
        if path_file:
            self.load_path_file(os.path.expanduser(path_file))
        # 可选: 启动就把指定索引标成停靠点 ("3,7,12")
        if dock_indices:
            for tok in dock_indices.split(","):
                tok = tok.strip()
                if not tok:
                    continue
                try:
                    idx = int(tok)
                except ValueError:
                    continue
                if 0 <= idx < len(self.points):
                    self.docks[idx] = self.dock_stay
            self.get_logger().info(f"标记停靠点索引: {sorted(self.docks)}")
            self.publish_all()

        self.get_logger().info(
            f"地图路径编辑就绪 | 点选话题={self.click_topic} 输出={self.output_root} "
            f"最小点距={self.min_dist:.2f}m 停靠时长={self.dock_stay:.0f}s "
            f"自动加密={('每 %.1fm 一点' % self.spacing) if self.spacing > 0 else '关'}")
        self.get_logger().info(
            "RViz: Fixed Frame=map, 添加 Publish Point 工具, "
            "MarkerArray 显示 /map_path_editor/markers")

    # ======================== 几何 ========================
    def recompute_yaws(self):
        """朝向取路径切向: 每个点朝向下一个点, 末点沿用最后一段."""
        n = len(self.points)
        for i in range(n - 1):
            dx = self.points[i + 1]["x"] - self.points[i]["x"]
            dy = self.points[i + 1]["y"] - self.points[i]["y"]
            if abs(dx) > 1e-9 or abs(dy) > 1e-9:
                self.points[i]["yaw"] = math.atan2(dy, dx)
        if n >= 2:
            self.points[-1]["yaw"] = self.points[-2]["yaw"]

    def total_length(self):
        return sum(math.hypot(self.points[i + 1]["x"] - self.points[i]["x"],
                              self.points[i + 1]["y"] - self.points[i]["y"])
                   for i in range(len(self.points) - 1))

    # ======================== 点选回调 ========================
    def on_click(self, msg: PointStamped):
        x, y = msg.point.x, msg.point.y
        if self.points:
            last = self.points[-1]
            if math.hypot(x - last["x"], y - last["y"]) < self.min_dist:
                self.get_logger().warn(
                    f"距上一点 < {self.min_dist:.2f}m, 忽略 (防手抖重复点)", throttle_duration_sec=1.0)
                return
        added, inserted = self._append_point(x, y)
        tag = " [停靠点]" if self.cursor in self.docks else ""
        self.get_logger().info(
            f"加点 #{self.cursor} ({x:.2f}, {y:.2f}){tag} 共 {len(self.points)} 点"
            + (f" (含自动加密 {inserted} 个, 间距<= {self.spacing:.1f}m)" if inserted else "")
            + f", 停靠 {len(self.docks)} 个")

    def _append_point(self, x, y):
        """追加一个路径点; 离上一点超过 densify_spacing 时先插中间的加密点。

        为什么要加密: 手画路径是「拐弯处才点一下」, 一段长直线只有首尾两个点。
        下游全是按路径点插值的 —— path_follower 的插值路径、waypoint_docking 的
        dock_route_idx 吸附 (最近路线点) 都会因为点稀而失真, 几十米一段时吸附误差
        能到米级。按间距等分后插值就等于手画折线本身, 吸附也变准。

        插入点标记 interp=True: 只在 RViz 里画成小点、不标序号, 也不当停靠候选点
        (停靠只标在点选的那个顶点上)。返回 (本次新增点数, 其中插入的加密点数)。
        """
        n_before = len(self.points)
        now = time.time()
        inserted = 0
        if self.points and self.spacing > 0.0:
            last = self.points[-1]
            d = math.hypot(x - last["x"], y - last["y"])
            segs = int(math.ceil(d / self.spacing))          # 段数; 1 = 不用插
            for k in range(1, segs):
                t = k / float(segs)
                self.points.append({
                    "x": last["x"] + (x - last["x"]) * t,
                    "y": last["y"] + (y - last["y"]) * t,
                    "yaw": 0.0,
                    "t": last["t"] + (now - last["t"]) * t,
                    "interp": True,
                })
                inserted += 1
        self.points.append({"x": x, "y": y, "yaw": 0.0, "t": now, "interp": False})
        self.cursor = len(self.points) - 1
        if self.dock_mode:
            self.docks[self.cursor] = self.dock_stay
        self.click_batch.append(len(self.points) - n_before)
        self.recompute_yaws()
        self.publish_all()
        return len(self.points) - n_before, inserted

    # ======================== 服务回调 ========================
    def on_undo(self, _req, res):
        if not self.points:
            res.success, res.message = False, "没有点可撤销"
            return res
        idx = len(self.points) - 1
        # 一次点选可能连带插入若干加密点: 整批退掉, 否则要按好几次才退得掉一个顶点
        n = min(self.click_batch.pop() if self.click_batch else 1, len(self.points))
        for _ in range(n):
            self.docks.pop(len(self.points) - 1, None)
            self.points.pop()
        self.cursor = max(0, min(self.cursor, len(self.points) - 1))
        self.recompute_yaws()
        self.publish_all()
        res.success = True
        res.message = f"已撤销 #{idx} (连同加密点共 {n} 个), 剩 {len(self.points)} 点"
        self.get_logger().info(res.message)
        return res

    def on_clear(self, _req, res):
        self.points.clear()
        self.docks.clear()
        self.click_batch.clear()
        self.cursor = 0
        self.publish_all()
        res.success, res.message = True, "已清空"
        self.get_logger().info(res.message)
        return res

    def on_next(self, _req, res):
        if not self.points:
            res.success, res.message = False, "还没有点"
            return res
        self.cursor = min(self.cursor + 1, len(self.points) - 1)
        self.publish_all()
        res.success = True
        res.message = self._cursor_desc()
        return res

    def on_prev(self, _req, res):
        if not self.points:
            res.success, res.message = False, "还没有点"
            return res
        self.cursor = max(self.cursor - 1, 0)
        self.publish_all()
        res.success = True
        res.message = self._cursor_desc()
        return res

    def on_mark_dock(self, _req, res):
        if not self.points:
            res.success, res.message = False, "还没有点"
            return res
        idx = self.cursor
        if idx in self.docks:
            del self.docks[idx]
            res.message = f"取消停靠点 #{idx}"
        else:
            self.docks[idx] = self.dock_stay
            res.message = f"标记停靠点 #{idx} ({self.dock_stay:.0f}s)"
        self.publish_all()
        res.success = True
        self.get_logger().info(res.message + f" | 停靠点索引 {sorted(self.docks)}")
        return res

    def on_dock_mode(self, req, res):
        self.dock_mode = bool(req.data)
        res.success = True
        res.message = f"停靠模式{'开' if self.dock_mode else '关'}"
        self.get_logger().info(res.message + " — 之后点的点" +
                               ("会同时标成停靠点" if self.dock_mode else "只作路径点"))
        return res

    def on_status(self, _req, res):
        # 状态查询不该因为"点少"就判失败，永远返回 success=True，点数是内容不是错误。
        res.success = True
        res.message = (f"点数={len(self.points)} 停靠点={sorted(self.docks)} "
                       f"光标=#{self.cursor} 总长={self.total_length():.2f}m "
                       f"加密间距={('%.1fm' % self.spacing) if self.spacing > 0 else '关'} "
                       f"停靠模式={'开' if self.dock_mode else '关'}")
        return res

    def _cursor_desc(self):
        p = self.points[self.cursor]
        dock = " [停靠点]" if self.cursor in self.docks else ""
        return (f"光标 #{self.cursor} ({p['x']:.2f}, {p['y']:.2f}) "
                f"yaw={math.degrees(p['yaw']):.0f}°{dock}")

    # ======================== 载入已有路线 ========================
    def load_path_file(self, path):
        pts = []
        try:
            with open(path, "r", encoding="utf-8") as f:
                for line in f:
                    s = line.strip()
                    if not s.startswith("- ["):
                        continue
                    try:
                        vals = [float(v) for v in s[3:].rstrip("]").split(",")]
                    except ValueError:
                        continue
                    if len(vals) >= 3:
                        pts.append({"x": vals[0], "y": vals[1], "yaw": vals[2],
                                    "t": vals[3] if len(vals) > 3 else time.time()})
        except OSError as exc:
            self.get_logger().error(f"载入失败 {path}: {exc}")
            return
        if not pts:
            self.get_logger().warn(f"{path} 解析出 0 点, 忽略")
            return
        self.points = pts
        # 载入的点不加密 (保留文件里的原始顶点, 也保住 dock_indices 的索引含义),
        # undo 仍按「一次退一个」处理
        self.click_batch = [1] * len(pts)
        self.cursor = len(pts) - 1
        self.recompute_yaws()
        self.get_logger().info(f"已载入 {len(pts)} 点: {path}")
        self.publish_all()

    # ======================== 保存 ========================
    def session_dir(self):
        session = self.session_name or latest_session_dir(self.output_root) or timestamp_str()
        d = os.path.join(self.output_root, session)
        os.makedirs(d, exist_ok=True)
        return d, session

    def on_save(self, _req, res):
        # 不限制最少点数：0/1 个点也照样存（存空路径时写成 recorded_path: []），
        # 方便先存一个只带停靠点、或者临时半成品的文件。
        d, session = self.session_dir()
        ts = timestamp_str()
        length = self.total_length()
        duration = (self.points[-1]["t"] - self.points[0]["t"]) if len(self.points) >= 2 else 0.0

        path_file = os.path.join(d, f"recorded_path_{ts}.yaml")
        try:
            with open(path_file, "w", encoding="utf-8") as f:
                f.write("# 示教路径 — RViz 地图点选生成 (map_path_editor)\n")
                f.write(f"# session: {session}\n")
                f.write(f"# 保存时间: {ts}\n")
                f.write(f"# 顶点数: {len(self.points)}\n")
                f.write(f"# 总长度: {length:.2f} m\n")
                f.write(f"# 持续时间: {duration:.1f} s\n")
                f.write("# 格式: [x, y, yaw, timestamp_sec]\n\n")
                f.write("/* path_recorder */:\n")
                f.write("  ros__parameters:\n")
                f.write(f'    global_frame: "{self.global_frame}"\n')
                f.write(f'    robot_frame: "{self.robot_frame}"\n')
                if self.points:
                    f.write("    recorded_path:\n")
                    for p in self.points:
                        f.write(f"      - [{p['x']:.3f}, {p['y']:.3f}, "
                                f"{p['yaw']:.3f}, {p['t']:.6f}]\n")
                else:
                    # 0 点时必须写成空列表，否则 YAML 里 recorded_path 会变成 null，
                    # 下游 path_loader 的 len(None) 会直接抛异常。
                    f.write("    recorded_path: []\n")
        except OSError as exc:
            res.success = False
            res.message = f"写路径失败: {exc}"
            return res

        dock_file = ""
        if self.docks:
            dock_file = os.path.join(d, f"dock_points_{ts}.yaml")
            # 停靠点顺序按路径索引排, 回放时按路线顺序停靠
            items = sorted(self.docks.items())
            try:
                with open(dock_file, "w", encoding="utf-8") as f:
                    f.write("# 停靠点列表 — RViz 地图点选生成 (map_path_editor)\n")
                    f.write(f"# session: {session}\n")
                    f.write(f"# 保存时间: {ts}\n")
                    f.write(f"# 停靠点数: {len(items)}\n")
                    f.write("# 来源路径点索引: "
                            + ", ".join(str(i) for i, _ in items) + "\n")
                    f.write("# 格式: [x, y, yaw, stay_sec]\n\n")
                    f.write("waypoint_docking:\n")
                    f.write("  ros__parameters:\n")
                    f.write(f'    global_frame: "{self.global_frame}"\n')
                    f.write(f"    default_stay_sec: {self.default_stay}\n")
                    f.write(f'    route_file: "{path_file}"\n')
                    f.write("    dock_points:\n")
                    for idx, stay in items:
                        p = self.points[idx]
                        f.write(f"      - [{p['x']:.3f}, {p['y']:.3f}, "
                                f"{p['yaw']:.3f}, {stay}]\n")
            except OSError as exc:
                res.success = False
                res.message = f"写停靠点失败: {exc}"
                return res

        res.success = True
        res.message = (f"已保存\n路线: {path_file}\n"
                       + (f"停靠点: {dock_file}\n" if dock_file else "停靠点: 未标记\n")
                       + f"顶点 {len(self.points)} 个, 停靠 {len(self.docks)} 个, "
                         f"总长 {length:.2f} m\n"
                         f"回放: ros2 launch fastlio_nav2_localization waypoint_docking_launch.py "
                         f"route_file:={path_file}"
                       + (f" points_file:={dock_file}" if dock_file else ""))
        self.get_logger().info(res.message)
        return res

    # ======================== 可视化 ========================
    def publish_all(self):
        self.publish_path()
        self.publish_markers()

    def publish_path(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame
        for p in self.points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = p["x"]
            ps.pose.position.y = p["y"]
            z, w = yaw_to_quat_z_w(p["yaw"])
            ps.pose.orientation.z = z
            ps.pose.orientation.w = w
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def publish_markers(self):
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()

        # 先 DELETEALL: 撤销/清空后 RViz 里不会残留旧点. 同一个数组内按序生效,
        # 所以紧跟其后的 ADD 不受影响.
        clear = Marker()
        clear.header.stamp = now
        clear.header.frame_id = self.global_frame
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        def base(ns, mid, mtype, scale):
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = self.global_frame
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            return m

        # 路径线
        line = base("path_line", 0, Marker.LINE_STRIP, 0.04)
        line.color.r, line.color.g, line.color.b, line.color.a = 0.1, 1.0, 0.3, 0.9
        for p in self.points:
            line.points.append(Point(x=p["x"], y=p["y"], z=0.02))
        arr.markers.append(line)

        # 顶点 (蓝) / 停靠点 (红, 更大). 自动插入的加密点画小一号、不标序号,
        # 免得密集路径被几十个 "12 / 13 / 14..." 文字糊住.
        for i, p in enumerate(self.points):
            interp = p.get("interp", False)
            s = base("vertices", i, Marker.SPHERE, 0.06 if interp else 0.12)
            s.pose.position.x, s.pose.position.y, s.pose.position.z = p["x"], p["y"], 0.03
            if interp:
                s.color.r, s.color.g, s.color.b, s.color.a = 0.2, 0.6, 1.0, 0.45
            else:
                s.color.r, s.color.g, s.color.b, s.color.a = 0.2, 0.6, 1.0, 0.8
            arr.markers.append(s)

            if i in self.docks:
                d = base("docks", i, Marker.SPHERE, 0.28)
                d.pose.position.x, d.pose.position.y, d.pose.position.z = p["x"], p["y"], 0.05
                d.color.r, d.color.g, d.color.b, d.color.a = 1.0, 0.15, 0.1, 0.85
                arr.markers.append(d)

            # 索引文字 (加密点不标)
            if not interp:
                t = base("labels", i, Marker.TEXT_VIEW_FACING, 0.28)
                t.pose.position.x, t.pose.position.y, t.pose.position.z = p["x"], p["y"], 0.45
                t.color.r = t.color.g = t.color.b = t.color.a = 1.0
                t.text = f"D{i}" if i in self.docks else str(i)
                arr.markers.append(t)

        # 光标 (黄环 + 朝向箭头)
        if self.points:
            p = self.points[self.cursor]
            c = base("cursor", 0, Marker.SPHERE, 0.20)
            c.pose.position.x, c.pose.position.y, c.pose.position.z = p["x"], p["y"], 0.08
            c.color.r, c.color.g, c.color.b, c.color.a = 1.0, 0.95, 0.1, 0.9
            arr.markers.append(c)

            a = base("cursor_dir", 0, Marker.ARROW, 0.5)
            a.pose.position.x, a.pose.position.y, a.pose.position.z = p["x"], p["y"], 0.08
            z, w = yaw_to_quat_z_w(p["yaw"])
            a.pose.orientation.z, a.pose.orientation.w = z, w
            a.scale.x = 0.5                     # 箭头长度
            a.scale.y, a.scale.z = 0.10, 0.10   # 杆径 / 箭头径
            a.color.r, a.color.g, a.color.b, a.color.a = 1.0, 0.95, 0.1, 0.9
            arr.markers.append(a)

        self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = MapPathEditor()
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
