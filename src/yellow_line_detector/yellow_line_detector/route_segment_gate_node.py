"""Gate yellow-line avoidance to selected straight legs of a recorded route.

Reads the same path_recorder/joined YAML that path_follower follows, detects
the long straight legs (the cleaning rows + return leg), projects map->robot
onto the polyline and publishes whether the robot is currently on one of the
allowed legs.

    /yellow_line_segment_gate/active   std_msgs/Bool
    /yellow_line_segment_gate/segment  std_msgs/Int32   (0 = turn/connector)
    /yellow_line_segment_gate/status   std_msgs/Float32MultiArray
                                       [active, segment, s, lateral_error, tracking]

The projection only searches a forward window around the previous progress,
so a route that passes close to itself (the return leg ends near the start)
cannot jump the progress back to leg 1.

Initialization is the other half of that problem: on a loop route the robot's
start can be *closer to the route's end* than to its beginning, so a plain
nearest-point projection locks the progress at the far end and the forward
window can never recover. We therefore wait until the robot has actually moved
a little (init_motion_min_m) and initialize with the **motion direction**
(`PathProjector.project_directional`), not a single-instant heading — during a
turn-in the instantaneous heading is perpendicular to every route edge.
Progress is also cleared when a new tracking segment starts, and after
reinit_after_off_frames consecutive projection failures.

Fail-safe: if TF is missing, the route is not loaded, or the robot is far off
the path, `active` is false (avoidance off). With no route file at all the
whole tracking period is treated as active, which matches a 2-point route.
"""

import math
import os

import collections

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Float32MultiArray, Int32
import tf2_ros
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException

from yellow_line_detector.route_gate import (
    PathProjector,
    detect_straight_segments,
    load_route_points,
    parse_segment_list,
    segment_at,
)


class RouteSegmentGate(Node):
    def __init__(self):
        super().__init__('yellow_line_segment_gate')

        self.declare_parameter('route_file', '')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('straight_only', True)
        self.declare_parameter('active_segments', '1,2,3,4,5,6')
        self.declare_parameter('min_straight_len_m', 50.0)
        self.declare_parameter('path_tracking_topic', '/path_tracking/active')
        self.declare_parameter('publish_rate_hz', 10.0)
        # 偏出路径判定 (m)：投影到路线的横向距离超过它 -> off-route，门控关闭。
        # 黄线避让本身会把车横向推开，1.5m 会和自己打架：2026-12-01 09:50 实测车被
        # 推到离线 1.5~1.6m，门控判定 off-route 后即使左侧黄线一直可见也不再介入。
        # 2026-12-01 放宽 1.5 -> 2.5m（仍能挡住真正跑飞的定位错误）。
        self.declare_parameter('max_lateral_error_m', 2.5)
        self.declare_parameter('forward_window_m', 20.0)
        self.declare_parameter('back_window_m', 2.0)
        self.declare_parameter('tf_timeout_sec', 0.05)
        # 进度初始化：等车真正开动一小段（>= init_motion_min_m），用「运动方向」而不是
        # 瞬时车头朝向做无窗口投影。环形路线首尾只差几米时，瞬时朝向在转弯中可能和
        # 路线两端的边都不匹配，会锁到错误的一端（2026-11-20 10:33 趟就是这个）。
        self.declare_parameter('init_motion_min_m', 0.6)
        self.declare_parameter('init_hist_sec', 2.5)
        # 连续多少帧投影失败后清掉进度，重新做一次方向初始化
        self.declare_parameter('reinit_after_off_frames', 30)
        # 段首/段尾边距 (m)：投影进度距该直段起点或终点不足此距离时，一律不放行。
        # 2026-11-20 16:21:56 实测：车到段尾（s 饱和在段末）后做原地转/换段，
        # segment_at 仍返回该段 → 门控保持开启，避让在最不该介入的拐角处推了车。
        # 2026-11-26 用户要求 2.5 -> 1.0：2.5 m 边距把"段尾最后 2.5 m"整段封死，
        # 而 11-24 第 6 条压线恰好发生在关门后的 8 s 内；1.0 m 只封最后 ~3 s。
        self.declare_parameter('segment_margin_m', 1.0)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self._tracking = False
        self._s_progress = None
        self._pose_hist = collections.deque()
        self._off_count = 0
        self._last_active = None
        self._last_segment = None
        self._tf_warn_stamp = 0.0

        self._segments = []
        self._projector = None
        self._straight_only = bool(self.get_parameter('straight_only').value)
        self._route_file = str(self.get_parameter('route_file').value)
        self._load_route()

        qos_tracking = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, self.get_parameter('path_tracking_topic').value,
            self._on_tracking, qos_tracking)

        self.pub_active = self.create_publisher(Bool, '~/active', 10)
        self.pub_segment = self.create_publisher(Int32, '~/segment', 10)
        self.pub_status = self.create_publisher(Float32MultiArray, '~/status', 10)
        # 当前直段左法向 [nx, ny, segment]：verifier 用它把黄线横移冻结在横向。
        self.pub_normal = self.create_publisher(Float32MultiArray, '~/normal', 10)

        rate = float(self.get_parameter('publish_rate_hz').value)
        self.create_timer(1.0 / max(rate, 1.0), self._tick)
        self.get_logger().info(
            f'route={self._route_file or "<none>"} straight_only={self._straight_only} '
            f'segments={[s.index for s in self._segments]} '
            f'active={sorted(parse_segment_list(self.get_parameter("active_segments").value))}')

    # ---------------------------------------------------------------- loading
    def _load_route(self):
        path = self._route_file
        if not path:
            self.get_logger().warn('no route_file: every tracking period counts as active')
            return
        path = os.path.expanduser(path)
        if not os.path.exists(path):
            self.get_logger().warn(f'route_file not found: {path}; gating disabled')
            return
        try:
            pts = load_route_points(path)
            min_len = float(self.get_parameter('min_straight_len_m').value)
            self._segments, _edges = detect_straight_segments(pts, min_len)
            self._projector = PathProjector(pts)
            self.get_logger().info(
                f'route loaded: {len(pts)} pts, {self._projector.length:.1f} m, '
                f'{len(self._segments)} straight legs'
                + ('' if self._segments else ' (none >= min_straight_len_m)'))
        except (OSError, ValueError) as exc:
            self.get_logger().warn(f'cannot parse route_file: {exc}')

    def _on_tracking(self, msg):
        was = self._tracking
        self._tracking = bool(msg.data)
        if self._tracking and not was:
            # 新一段路径开始：清掉进度，等车动起来后用运动方向重新初始化。
            self._s_progress = None
            self._off_count = 0
            self._pose_hist.clear()

    # ------------------------------------------------------------------- loop
    def _tick(self):
        straight_only = bool(self.get_parameter('straight_only').value)
        active_set = parse_segment_list(self.get_parameter('active_segments').value)

        index = 0
        s = -1.0
        dist = -1.0
        active = False

        if not straight_only or self._projector is None:
            active = self._tracking
        elif self._tracking:
            pose = self._lookup_pose()
            if pose is not None:
                x, y = pose
                now = self.get_clock().now().nanoseconds / 1e9
                self._pose_hist.append((now, x, y))
                while (self._pose_hist and
                       now - self._pose_hist[0][0] >
                       float(self.get_parameter('init_hist_sec').value)):
                    self._pose_hist.popleft()
                if self._s_progress is None:
                    s_new, dist = self._project_initial(x, y)
                else:
                    s_new, dist = self._projector.project(
                        x, y, self._s_progress,
                        back_m=float(self.get_parameter('back_window_m').value),
                        forward_m=float(self.get_parameter('forward_window_m').value))
                if s_new is not None and dist <= float(
                        self.get_parameter('max_lateral_error_m').value):
                    self._off_count = 0
                    self._s_progress = s_new
                    s = s_new
                    seg = segment_at(self._segments, s)
                    index = seg.index if seg else 0
                    allowed = (not active_set) or (index in active_set)
                    active = index != 0 and allowed
                    margin = float(self.get_parameter('segment_margin_m').value)
                    if seg is not None and (s - seg.s_start < margin or
                                            seg.s_end - s < margin):
                        active = False      # 段首/段尾（进弯、原地转、换段）不启用
                else:
                    # Off the path: keep progress, stop avoidance after a short
                    # grace period instead of flapping.
                    self._off_count += 1
                    if self._s_progress is not None:
                        s = self._s_progress
                    if self._off_count > int(
                            self.get_parameter('reinit_after_off_frames').value):
                        self._s_progress = None
                        self._off_count = 0

        self.pub_active.publish(Bool(data=active))
        self.pub_segment.publish(Int32(data=index))
        seg_now = next((s for s in self._segments if s.index == index), None)
        nx = ny = 0.0
        if seg_now is not None:
            dx = seg_now.end_xy[0] - seg_now.start_xy[0]
            dy = seg_now.end_xy[1] - seg_now.start_xy[1]
            length = math.hypot(dx, dy)
            if length > 1e-6:
                nx, ny = -dy / length, dx / length   # 左法向，和 cte>0=左一致
        self.pub_normal.publish(
            Float32MultiArray(data=[nx, ny, float(index)]))
        status = Float32MultiArray()
        status.data = [float(active), float(index), float(s), float(dist),
                       float(self._tracking)]
        self.pub_status.publish(status)

        if active != self._last_active or index != self._last_segment:
            if active:
                self.get_logger().info(f'黄线门控: 段 {index} 放行 (s={s:.1f} m)')
            elif self._last_active:
                self.get_logger().info(
                    f'黄线门控: 段 {index} 关闭 (s={s:.1f} m, 当前在转弯/换道)'
                    if index == 0 else f'黄线门控: 段 {index} 不触发')
            self._last_active = active
            self._last_segment = index

    def _project_initial(self, x, y):
        """无进度时用「运动方向」做无窗口投影；车还没动起来就先不放行。"""
        if not self._pose_hist:
            return None, float('inf')
        t0, x0, y0 = self._pose_hist[0]
        dx, dy = x - x0, y - y0
        dist = math.hypot(dx, dy)
        if dist < float(self.get_parameter('init_motion_min_m').value):
            return None, float('inf')
        moving = math.atan2(dy, dx)
        return self._projector.project_directional(
            x, y, moving,
            max_dist=float(self.get_parameter('max_lateral_error_m').value))

    def _lookup_pose(self):
        now = self.get_clock().now().nanoseconds / 1e9
        try:
            tf = self.tf_buffer.lookup_transform(
                self.get_parameter('global_frame').value,
                self.get_parameter('robot_frame').value,
                Time(),
                timeout=Duration(
                    seconds=float(self.get_parameter('tf_timeout_sec').value)))
            t = tf.transform.translation
            return t.x, t.y
        except (LookupException, ConnectivityException, ExtrapolationException) as exc:
            if now - self._tf_warn_stamp > 5.0:
                self.get_logger().warn(
                    f'TF {self.get_parameter("global_frame").value}->'
                    f'{self.get_parameter("robot_frame").value} unavailable: {exc}')
                self._tf_warn_stamp = now
            return None


def main(args=None):
    rclpy.init(args=args)
    node = RouteSegmentGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
