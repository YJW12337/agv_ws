#!/usr/bin/env python3
"""把原始 RSAIRY 点云 /rslidar_points 转成 ROS 轴并重发布给定位/避障。

背景:
  FAST-LIO 在 scan_to_map_enable=false 时只做 IMU 去畸变出云, 不估位姿、不修陀螺零偏。
  去畸变点云挂在自由递推的 body 系上, 静止时也会随 IMU 零偏残差单调漂移,
  灌给 BEVPlace 后表现为 map->odom 一直漂 (见 mapping_sessions/fastlio_imu_init_debug.txt)。

  原始 /rslidar_points 挂在固定的雷达系上, 不经过 IMU, 静止时零漂移。
  本节点只做轴换序 + 重打 frame, 不改点云几何, 输出 /cloud_registered_imu_raw
  在定位链路里顶替 /cloud_registered_imu 作为 BEVPlace 的 pointcloud_topic。

时间戳 (restamp_with_ros_time, 默认 false):
  当前 rslidar 配置 use_lidar_clock=false, /rslidar_points 的 header.stamp 已经由驱动
  用**主机 ROS 时间**在扫描起始时刻打上, 与 /odom、TF 同域。直接透传即可让
  lookup_transform(odom, lidar, stamp) 配到点云内容真正对应的 odom。

  曾经驱动改用雷达自带时钟 (与 ROS 差 -123s、约 0.5 倍速), 透传会让下游 TF 查询全部
  失败并退化成"最新 TF"; 当时才需要用接收时刻重打 stamp。但重打会掩盖链路延迟:
  点云内容 2s 旧、stamp 却是 now, BEVPlace 的 frame_age 永远健康、TF "精确命中"却配错
  时刻。只有雷达时钟重新脱离 ROS 域时才需要把本开关设回 true。

轴约定 (现场标定 + FAST-LIO extrinsic_R 推导, 与 odom bridge 一致):
  原始 RSAIRY 雷达系:  X 向下, Y 向左, Z 向前  (Z 朝前, 别按常规 Z 朝上解读)
  ROS/Nav2 目标系:     X 向前, Y 向左, Z 向上
  转换:  x_ros = +z_raw, y_ros = +y_raw, z_ros = -x_raw
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np


class RawRslidarToRosCloud(Node):
    def __init__(self):
        super().__init__("raw_rslidar_to_ros_cloud")
        self.declare_parameter("input_cloud_topic", "/rslidar_points")
        self.declare_parameter("output_cloud_topic", "/cloud_registered_imu_raw")
        self.declare_parameter("output_frame_id", "imu_link")
        # 与 FAST-LIO 的 point_filter_num 对齐, 压低原始稠密云的点量。
        self.declare_parameter("point_filter_num", 2)
        # 保留驱动打好的 ROS 时间 stamp（见文件头"时间戳"一节）。
        self.declare_parameter("restamp_with_ros_time", False)
        # 输入订阅深度：BEST_EFFORT 下留给 DDS 的缓冲帧数。转换只要 ~15ms/帧，
        # 10Hz 下队列基本为空；实测深度 3 会让 Python 侧只能收到 ~7Hz，10 能到 ~9Hz。
        # 只有 Python 进程被长时间卡住时才会积压，届时日志里的 stamp 偏差会立刻变大。
        self.declare_parameter("input_qos_depth", 10)
        # 雷达 stamp 与 ROS 时间的偏差诊断：只影响日志，不参与打 stamp。
        self.declare_parameter("sensor_skew_report_period_sec", 10.0)
        self.declare_parameter("sensor_skew_warn_sec", 1.0)

        in_topic = self.get_parameter("input_cloud_topic").value
        out_topic = self.get_parameter("output_cloud_topic").value
        self.output_frame_id = self.get_parameter("output_frame_id").value
        self.point_filter_num = max(1, int(self.get_parameter("point_filter_num").value))
        self.restamp_with_ros_time = bool(self.get_parameter("restamp_with_ros_time").value)
        self.input_qos_depth = max(1, int(self.get_parameter("input_qos_depth").value))
        self.sensor_skew_report_period_sec = float(
            self.get_parameter("sensor_skew_report_period_sec").value)
        self.sensor_skew_warn_sec = float(self.get_parameter("sensor_skew_warn_sec").value)
        # 偏差/速率诊断状态：第一帧作为速率基准，之后每 report_period 打一次。
        self._skew_ref: tuple = None
        self._last_skew_report_sec = 0.0
        # 单帧转换耗时 EMA，用来确认 400ms 的慢路径没有回来。
        self._proc_ms = 0.0
        # 输入/输出帧计数，用来确认「驱动 10Hz -> 转换 10Hz」没有在 Python 侧掉帧。
        self._in_count = 0
        self._out_count = 0
        self._prev_in_count = 0
        self._prev_out_count = 0

        # BEST_EFFORT 订阅：与 RELIABLE 发布端兼容（只有 RELIABLE 订阅 + BEST_EFFORT 发布
        # 才不兼容），同时允许 DDS 丢弃旧样本。用 RELIABLE 时驱动发布线程要等逐帧确认，
        # 10Hz 下队列会被填满、点云内容能滞后 2s。
        self.sub = self.create_subscription(
            PointCloud2, in_topic, self.cb, QoSProfile(
                depth=self.input_qos_depth,
                reliability=QoSReliabilityPolicy.BEST_EFFORT))
        # 输出用 BEST_EFFORT：BEVPlace/避障都按 sensor_qos(BEST_EFFORT) 订阅；慢订阅者
        # （如 PyTorch 推理）跟不上时允许 DDS 丢旧样本，不反压本节点、再反压到驱动。
        self.pub = self.create_publisher(
            PointCloud2, out_topic, QoSProfile(
                depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(
            f"raw rslidar -> ROS 轴重发布: {in_topic} -> {out_topic} "
            f"(frame={self.output_frame_id}, filter={self.point_filter_num}, "
            f"in_qos_depth={self.input_qos_depth}, "
            f"restamp={self.restamp_with_ros_time})")

    def _report_sensor_skew(self, sensor_stamp_sec: float, ros_stamp_sec: float) -> None:
        """低频报告雷达 stamp 与 ROS 时间的偏差及其速率（只诊断，不参与打 stamp）。

        速率≈1.0 而偏差恒定为正，说明是链路延迟（队列积压），不是雷达时钟漂移；
        速率明显<1 才是雷达时钟变慢。proc_ms 是单帧转换耗时，正常约 15ms
        （旧逐点路径 250~400ms）。
        """
        skew = ros_stamp_sec - sensor_stamp_sec
        if self._skew_ref is None:
            # 第一帧只建立速率基准，避免把“开机至今”当成一个统计窗口。
            self._skew_ref = (sensor_stamp_sec, ros_stamp_sec)
            self._last_skew_report_sec = ros_stamp_sec
            return
        if (ros_stamp_sec - self._last_skew_report_sec) < self.sensor_skew_report_period_sec:
            return
        elapsed = ros_stamp_sec - self._last_skew_report_sec
        self._last_skew_report_sec = ros_stamp_sec
        ref_sensor, ref_ros = self._skew_ref
        sensor_dt = sensor_stamp_sec - ref_sensor
        ros_dt = ros_stamp_sec - ref_ros
        rate = (sensor_dt / ros_dt) if abs(ros_dt) > 1e-6 else float("nan")
        in_hz = ((self._in_count - self._prev_in_count) / elapsed
                 if elapsed > 1e-6 else float("nan"))
        out_hz = ((self._out_count - self._prev_out_count) / elapsed
                  if elapsed > 1e-6 else float("nan"))
        self._prev_in_count = self._in_count
        self._prev_out_count = self._out_count
        text = (f"雷达 stamp 与 ROS 时间偏差 {skew:+.2f}s（速率 {rate:.2f}x，"
                f"in={in_hz:.1f}Hz out={out_hz:.1f}Hz，单帧转换 {self._proc_ms:.1f}ms，"
                f"restamp={self.restamp_with_ros_time}）")
        if self.restamp_with_ros_time and abs(skew) < self.sensor_skew_warn_sec:
            return
        if abs(skew) >= self.sensor_skew_warn_sec:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    @staticmethod
    def _cloud_to_xyz(msg: PointCloud2):
        """向量化解析 PointCloud2 的 x/y/z，返回 (N,3) float32；字段不支持时返回 None。

        逐点 read_points() 在这台 Jetson 上实测 400ms/帧，是点云链路只跑出 2Hz 的原因。
        np.frombuffer + 切片只需几毫秒。
        """
        offsets = {}
        for field in msg.fields:
            if field.name in ("x", "y", "z"):
                if field.datatype != PointField.FLOAT32:
                    return None
                offsets[field.name] = field.offset
        if len(offsets) != 3 or msg.width == 0 or msg.height == 0:
            return None

        buf = np.frombuffer(msg.data, dtype=np.uint8)
        row_bytes = msg.width * msg.point_step
        buf = buf.reshape(msg.height, msg.row_step)[:, :row_bytes]
        raw = buf.reshape(-1, msg.point_step)

        dtype = np.dtype(">f4") if msg.is_bigendian else np.dtype("<f4")
        xyz = np.empty((raw.shape[0], 3), dtype=np.float32)
        for i, name in enumerate(("x", "y", "z")):
            off = offsets[name]
            xyz[:, i] = raw[:, off:off + 4].copy().view(dtype).ravel()
        return xyz[np.isfinite(xyz).all(axis=1)]

    def cb(self, msg: PointCloud2):
        t0 = time.perf_counter()
        self._in_count += 1
        try:
            pts = self._cloud_to_xyz(msg)
        except Exception as e:
            self.get_logger().warn(
                f"向量化解析点云失败，改用慢速路径: {e}", throttle_duration_sec=30.0)
            pts = None
        if pts is None:
            # 非 float32 x/y/z 的罕见格式才退回慢路径。
            try:
                pts = np.array([[p[0], p[1], p[2]] for p in pc2.read_points(
                    msg, field_names=("x", "y", "z"), skip_nans=True)], dtype=np.float32)
            except Exception as e:
                self.get_logger().warn(f"读取点云失败: {e}", throttle_duration_sec=5.0)
                return
        if pts.shape[0] == 0:
            return
        pts = pts[::self.point_filter_num]
        # RSAIRY 原始系 -> ROS: x_ros=+z_raw, y_ros=+y_raw, z_ros=-x_raw
        out = np.stack([pts[:, 2], pts[:, 1], -pts[:, 0]], axis=1).astype(np.float32)

        # 自己造 header，不再改写入参 msg.header（原来直接把 msg.header 交出去会污染上游消息）。
        now_msg = self.get_clock().now().to_msg()
        sensor_stamp_sec = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

        header = Header()
        header.frame_id = self.output_frame_id
        header.stamp = now_msg if self.restamp_with_ros_time else msg.header.stamp
        out_msg = pc2.create_cloud_xyz32(header, out)
        self.pub.publish(out_msg)
        self._out_count += 1

        dt_ms = (time.perf_counter() - t0) * 1000.0
        self._proc_ms = 0.9 * self._proc_ms + 0.1 * dt_ms if self._proc_ms else dt_ms
        self._report_sensor_skew(
            sensor_stamp_sec, now_msg.sec + now_msg.nanosec * 1e-9)


def main():
    rclpy.init()
    node = RawRslidarToRosCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
