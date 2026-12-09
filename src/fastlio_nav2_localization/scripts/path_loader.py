#!/usr/bin/env python3
# ============================================================================
# path_loader.py — 加载录制路径并触发回放
#
# 功能:
#   1. 读取 path_recorder 保存的 YAML 路径文件
#   2. 转换为 nav_msgs/Path, 发布到 /teach_path (供 path_follower)
#   3. (可选) 作为 NavigateThroughPoses action 发送给 Nav2
#
# 用法:
#   # 手动: 加载 + 发布, 等待 path_follower 启动后按需跟踪
#   ros2 run fastlio_nav2_localization path_loader.py \
#     path_file:=mapping_sessions/2026-08-07_15-30-00/recorded_path_2026-08-07_15-32-00.yaml
#
#   # 配合 path_follower: 加载 → 发布 → 自动调用 start_follow
#   ros2 run fastlio_nav2_localization path_loader.py \
#     path_file:=... publish_only:=false auto_start:=true
#
#   # 使用 Nav2 navigate_through_poses
#   ros2 run fastlio_nav2_localization path_loader.py \
#     path_file:=... use_nav2:=true
# ============================================================================

import os
import sys
import math
import yaml

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Quaternion
from std_srvs.srv import Trigger


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


# ---------------- 2D 刚体 (x, y, yaw) 工具 ----------------
def _norm(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def se2_compose(a, b):
    """a ∘ b: 先按 b 变换, 再按 a 变换."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1],
            a[1] + s * b[0] + c * b[1],
            _norm(a[2] + b[2]))


def se2_inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]),
            -(-s * a[0] + c * a[1]),
            _norm(-a[2]))



def parse_path_yaml(filepath: str) -> dict:
    """解析 path_recorder 生成的 YAML, 返回 {global_frame, robot_frame, poses}."""
    with open(filepath, "r") as f:
        data = yaml.safe_load(f)

    # YAML 格式: /* path_recorder */: ros__parameters: recorded_path: [...]
    params = None
    for key, value in data.items():
        if isinstance(value, dict) and "ros__parameters" in value:
            params = value["ros__parameters"]
            break

    if params is None:
        raise ValueError(f"无法解析 {filepath}: 缺少 ros__parameters")

    raw = params.get("recorded_path", [])
    if len(raw) < 2:
        raise ValueError(f"路径点数不足: {len(raw)} < 2")

    poses = []
    for entry in raw:
        x, y, yaw = float(entry[0]), float(entry[1]), float(entry[2])
        t = float(entry[3]) if len(entry) > 3 else 0.0
        poses.append({"x": x, "y": y, "yaw": yaw, "t": t})

    return {
        "global_frame": params.get("global_frame", "map"),
        "robot_frame": params.get("robot_frame", "base_footprint"),
        "poses": poses,
    }


class PathLoader(Node):
    def __init__(self):
        super().__init__("path_loader")
        self._data = None
        self._path_msg = None

        # ---- 参数 ----
        self.declare_parameter("path_file", "")
        self.declare_parameter("publish_only", False)       # True=仅发布,不调用服务
        self.declare_parameter("auto_start", True)          # 发布后自动 start_follow
        self.declare_parameter("use_nav2", False)           # 用 Nav2 代替 pure_pursuit
        self.declare_parameter("loop", False)               # 循环 (到终点后重新从头)
        self.declare_parameter("publish_rate", 1.0)         # 路径发布频率 (Hz)
        # 回放对齐: 路径文件存的是 odom 原坐标, 这里按当前定位搬一次到 target_frame.
        self.declare_parameter("target_frame", "map")
        self.declare_parameter("align_mode", "robot_start")  # robot_start / map_odom / none
        self.declare_parameter("robot_frame", "")            # 空 = 用文件里记的 robot_frame
        self.declare_parameter("align_timeout", 10.0)        # 等 TF 的时限 (s)

        path_file = self.get_parameter("path_file").value
        if not path_file or not os.path.isfile(str(path_file)):
            self.get_logger().error(f"路径文件不存在: {path_file}")
            self._data = None
            return

        # ---- 解析 YAML ----
        try:
            self._data = parse_path_yaml(str(path_file))
            self.get_logger().info(
                f"📂 加载路径: {path_file}  "
                f"共 {len(self._data['poses'])} 点  "
                f"frame={self._data['global_frame']}"
            )
        except Exception as e:
            self.get_logger().error(f"加载失败: {e}")
            self._data = None
            return

        # ---- TF (回放对齐用) ----
        import tf2_ros
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._align_t0 = self.get_clock().now()

        # ---- 发布者 ----
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._path_pub = self.create_publisher(Path, "/teach_path", qos)

        # ---- 构建 Path 消息 (要先对齐, 所以延迟到 TF 可用的那一拍, 见 _publish_path) ----
        self._path_msg = None

        # ---- 定时发布 (供 pure_pursuit_follower 接收) ----
        rate = self.get_parameter("publish_rate").value
        self._pub_timer = self.create_timer(1.0 / rate, self._publish_path)

        # ---- path_follower 服务客户端 (非 Nav2 模式) ----
        self._use_nav2 = self.get_parameter("use_nav2").value
        if not self._use_nav2:
            self._start_cli = self.create_client(Trigger, "/path_follower/start_follow")
            self._stop_cli  = self.create_client(Trigger, "/path_follower/stop")

        # ---- Nav2 navigate_through_poses action 客户端 ----
        if self._use_nav2:
            from nav2_msgs.action import NavigateThroughPoses
            from rclpy.action import ActionClient
            self._nav2_client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
            self.get_logger().info("将使用 Nav2 navigate_through_poses")

        # ---- 自动启动 ----
        if self.get_parameter("auto_start").value:
            self._start_timer = self.create_timer(1.0, self._auto_start)
            self._start_timer.cancel()   # 先取消
            self._start_timer.reset()    # 1 秒后执行, 等 pure_pursuit_follower 就绪

        self.get_logger().info(
            f"PathLoader 就绪 — 发布到 /teach_path  "
            f"{'Nav2' if self._use_nav2 else 'path_follower'} 模式"
        )

    # ==================== 回放对齐 ====================
    def _lookup_pose(self, parent: str, child: str):
        """TF: 查 child 在 parent 里的平面位姿 (x, y, yaw); 查不到返回 None."""
        from rclpy.time import Time
        from rclpy.duration import Duration
        try:
            t = self._tf_buffer.lookup_transform(
                parent, child, Time(), timeout=Duration(seconds=0.3))
        except Exception as e:
            self.get_logger().debug(f"lookup {parent}<-{child} 失败: {e!r}")
            return None
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (tr.x, tr.y, yaw)

    def _compute_alignment(self):
        """返回把文件坐标搬到 target_frame 的平面刚体 T, 以及文字说明.

        T = pose(target←robot) ∘ inverse(pose(文件帧←robot))  —— 用"车现在在哪"做锚:
        录制造出的路径起点落在车当前位姿上, 之后整条路径相对它整体平移/旋转过去.
        为什么不直接用 TF 的 map->odom: odom 是每次开机 FAST-LIO 新建的世界帧,
        录和放不是同一次运行时 odom 原点完全不同, 直接套 map->odom 会整体错位.
        """
        file_frame = self._data["global_frame"]
        target = self.get_parameter("target_frame").value
        mode = str(self.get_parameter("align_mode").value).lower()

        if mode == "none" or file_frame == target:
            return (0.0, 0.0, 0.0), f"不搬 ({file_frame})"

        if mode == "map_odom":
            # 只在"录和放是同一次 FAST-LIO 运行"时有意义
            t = self._lookup_pose(target, file_frame)
            if t is None:
                return None, ""
            return t, f"{file_frame}→{target} (当前 TF)"

        if mode != "robot_start":
            self.get_logger().warn(f"未知 align_mode='{mode}', 按 robot_start 处理")

        # 文件里记的 robot_frame 可能已经不在 TF 树里 (老文件写的是 base_footprint,
        # 而 FAST-LIO/导航栈用的是 base_link) → 挨个试, 用第一个查得到的.
        robot = None
        for cand in (self.get_parameter("robot_frame").value,
                     self._data["robot_frame"], "base_link", "base_footprint"):
            if not cand or self._lookup_pose(target, cand) is None:
                continue
            robot = cand
            break
        if robot is None:
            return None, ""

        p_now_file = self._lookup_pose(file_frame, robot)
        p_now_tgt = self._lookup_pose(target, robot)
        if p_now_file is None or p_now_tgt is None:
            return None, ""
        return (se2_compose(p_now_tgt, se2_inverse(p_now_file)),
                f"{file_frame}→{target} (路径起点对到车当前位姿)")

    # ==================== 构建 Path 消息 ====================
    def _build_path_msg(self, T, frame: str) -> Path:
        msg = Path()
        msg.header.frame_id = frame
        for p in self._data["poses"]:
            x, y, yaw = se2_compose(T, (p["x"], p["y"], p["yaw"]))
            ps = PoseStamped()
            ps.header.frame_id = frame
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = 0.0
            ps.pose.orientation = yaw_to_quat(yaw)
            msg.poses.append(ps)
        return msg

    def _ensure_aligned(self) -> bool:
        """对齐只做一次 (之后再算会随车移动而漂). TF 没好就等, 超时报错."""
        if self._path_msg is not None:
            return True
        if self._data is None:
            return False
        T, note = self._compute_alignment()
        if T is None:
            waited = (self.get_clock().now() - self._align_t0).nanoseconds * 1e-9
            if waited < float(self.get_parameter("align_timeout").value):
                self.get_logger().warn(
                    f"等待 TF 对齐 {self.get_parameter('align_mode').value} "
                    f"({waited:.1f}s)", throttle_duration_sec=2.0)
                return False
            self.get_logger().error(
                f"❌ {waited:.0f}s 内拿不到 TF, 路径无法对齐到 "
                f"{self.get_parameter('target_frame').value}, 按原坐标发布")
            T = (0.0, 0.0, 0.0)
            note = "对齐失败, 原坐标"
        frame = (self._data["global_frame"]
                 if note.startswith(("不搬", "对齐失败"))
                 else self.get_parameter("target_frame").value)
        self._path_msg = self._build_path_msg(T, frame)
        dx, dy, dyaw = T
        self.get_logger().info(
            f"🎯 回放对齐: {note} — 平移 {math.hypot(dx, dy):.2f}m, "
            f"航向 {math.degrees(dyaw):.1f}°  frame={frame}")
        return True

    # ==================== 发布路径 ====================
    def _publish_path(self):
        if not self._ensure_aligned():
            return
        self._path_msg.header.stamp = self.get_clock().now().to_msg()
        self._path_pub.publish(self._path_msg)

    # ==================== 自动启动 ====================
    def _auto_start(self):
        # 路径还没对齐好 (等 TF) 就先别发 start, 1s 后再试
        if not self._ensure_aligned():
            self._start_timer.reset()
            return
        self._start_timer.cancel()

        if self._use_nav2:
            self._start_nav2()
        else:
            self._start_pure_pursuit()

    def _start_pure_pursuit(self):
        if not self._start_cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn("⚠ path_follower 未就绪, 重试...")
            self._start_timer.reset()
            return
        req = Trigger.Request()
        future = self._start_cli.call_async(req)
        future.add_done_callback(self._start_result_cb)

    def _start_result_cb(self, future):
        try:
            res = future.result()
            if res.success:
                self.get_logger().info(f"▶ pure_pursuit 开始跟踪: {res.message}")
            else:
                self.get_logger().error(f"❌ 启动失败: {res.message}")
        except Exception as e:
            self.get_logger().error(f"调用 start_follow 异常: {e}")

    def _start_nav2(self):
        if self._path_msg is None:
            self.get_logger().error("❌ 路径还没对齐, 不发送 Nav2 目标")
            return
        if not self._nav2_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("❌ Nav2 navigate_through_poses action 不可用")
            return

        from nav2_msgs.action import NavigateThroughPoses
        goal = NavigateThroughPoses.Goal()
        goal.poses = self._path_msg.poses
        self.get_logger().info(f"▶ 发送 Nav2 navigate_through_poses: {len(goal.poses)} 点")
        self._nav2_client.send_goal_async(goal).add_done_callback(self._nav2_goal_cb)

    def _nav2_goal_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("❌ Nav2 目标被拒绝")
            return
        self.get_logger().info("✅ Nav2 目标已接受, 开始导航")


def main():
    rclpy.init(args=sys.argv)

    # 构造参数: 第一个位置参数 → path_file
    from rclpy.utilities import remove_ros_args
    remaining = remove_ros_args(sys.argv)
    if len(remaining) > 1 and not remaining[1].startswith("--"):
        sys.argv = [sys.argv[0], "--ros-args", "-p", f"path_file:={remaining[1]}"]
        if len(remaining) > 2:
            sys.argv.extend(["-p", f"auto_start:={remaining[2]}"])

    node = PathLoader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
