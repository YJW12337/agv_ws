#!/usr/bin/env python3
"""把 rslidar_sdk 的原始 IMU 转成 REP-103 并重发布给 robot_localization EKF。

动机：
- rslidar_sdk 的 /rslidar_imu_data 是 RSAIRY 雷达芯片原始轴，实测静置时重力（比力）
  落在 +Y 轴（且加速度单位是 g，不是 m/s²），与 ROS REP-103（X 前 / Y 左 / Z 上）不一致，
  直接喂 EKF 会导致 roll/pitch 全错。
- 该话题是 best_effort QoS，且没有 covariance；这里补齐 covariance 并重发布。
  QoS 说明：订阅用 best_effort 匹配 rslidar 的 best_effort 发布；发布用 reliable，
  因为可靠发布者同时兼容 reliable 和 best_effort 订阅者（DDS 只有「best_effort 发布
  + reliable 订阅」这一种组合不兼容），无论 robot_localization 用哪种 QoS 订阅都能收到。

轴转换通过「轴重映射 + 每轴符号」表达，比旋转矩阵更直观、便于静置标定。
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu

_AXIS_INDEX = {"x": 0, "y": 1, "z": 2}


def _parse_axis(value: str) -> str:
    axis = value.strip().lower()
    if axis not in _AXIS_INDEX:
        raise ValueError(f"非法轴名: {value!r}（应为 x/y/z）")
    return axis


def _gravity_to_orientation(acc):
    """从比力（REP-103，静置 ≈ (0,0,+g)）估 roll/pitch，返回 (qx,qy,qz,qw)，yaw 固定 0。

    ZYX 约定下 roll/pitch 与比力的关系：
      roll  = atan2(ay, az)
      pitch = atan2(-ax, sqrt(ay²+az²))
    yaw 无法由重力确定，取 0（EKF 用 gyro/轮速融合 yaw，不消费该四元数的 yaw）。
    四元数按 tf2 的 ZYX 约定给出；yaw=0 时 qz = -sin(φ/2)sin(θ/2) 非零，不能省略，
    否则四元数不归一化。
    """
    ax, ay, az = acc
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
    half_roll = 0.5 * roll
    half_pitch = 0.5 * pitch
    sr, cr = math.sin(half_roll), math.cos(half_roll)
    sp, cp = math.sin(half_pitch), math.cos(half_pitch)
    qx = sr * cp
    qy = cr * sp
    qz = -sr * sp
    qw = cr * cp
    return qx, qy, qz, qw


class ImuRepublishNode(Node):
    def __init__(self):
        super().__init__("imu_republish_node")

        self.input_topic = str(self.declare_parameter("input_topic", "/rslidar_imu_data").value)
        self.output_topic = str(self.declare_parameter("output_topic", "/imu/data").value)
        self.output_frame = str(self.declare_parameter("output_frame", "imu_link").value)
        self.use_system_time = bool(self.declare_parameter("use_system_time", False).value)

        # 输出 x/y/z 各取输入的哪个轴。默认给 RSAIRY 实测标定值：
        # 重力（比力）在 +Y 轴、前进方向在 -Z，得到 输出 x(前)←-输入z、y(左)←-输入x、z(上)←+输入y。
        self.axis_map = [
            _parse_axis(self.declare_parameter("axis_map_x", "z").value),
            _parse_axis(self.declare_parameter("axis_map_y", "x").value),
            _parse_axis(self.declare_parameter("axis_map_z", "y").value),
        ]
        # 每轴符号。默认给出一个 det=+1 的纯旋转（镜像会让陀螺仪作为轴向量额外反号，
        # 保持 det=+1 才能对 gyro 和 acc 用同一套变换）。符号以静置标定为准。
        self.sign = [
            float(self.declare_parameter("sign_x", -1.0).value),
            float(self.declare_parameter("sign_y", -1.0).value),
            float(self.declare_parameter("sign_z", 1.0).value),
        ]

        self.gyro_cov = float(self.declare_parameter("gyro_cov", 0.01).value)
        self.acc_cov = float(self.declare_parameter("acc_cov", 0.1).value)

        # rslidar 的 RSAIRY 加速度是 g 单位（acceUnit = acclFsr/32768），需乘 g 转 m/s²；
        # 陀螺仪已是 rad/s，无需缩放。
        self.acc_scale = float(self.declare_parameter("acc_scale", 9.80665).value)
        self.gyro_scale = float(self.declare_parameter("gyro_scale", 1.0).value)

        # yaw 陀螺零偏（rad/s）：静置采样 /imu/data 的 angular_velocity.z 均值，直接填这里。
        # 在重映射后、运动门控前减去，消除零偏造成的 yaw 漂移（左转/右转不对称的根源）。
        self.gyro_bias_z = float(self.declare_parameter("gyro_bias_z", 0.0).value)

        # ---- 方案1：给 FAST-LIO 的第二路 IMU（保持原始轴序，只做零偏/刻度校准）----
        # 背景：FAST-LIO 直接订阅 rslidar 的 /rslidar_imu_data，看不到上面的轴重映射、
        # gyro_scale 和 gyro_bias_z。实测每轮导航 FAST-LIO 的 map->odom 航向都被纠正
        # +2.0~2.4°（四次里四次同号，是系统性偏差不是噪声），量级与 0.275°/s 的零偏吻合。
        # 这里额外发一路「轴序、加速度单位（仍是 g）、时间戳（仍是原始雷达时钟）全不变」
        # 的 IMU，只把 gyro_bias_z 和 gyro_scale 折算进去。把 FAST-LIO 的 common.imu_topic
        # 指过来即可，extrinsic_R / extrinsic_T 一个字都不用改（因为轴序没变）。
        # 三个红线：
        #   1. 时间戳必须用 msg.header.stamp（不能用 use_system_time），要和点云同一时钟域；
        #   2. 绝不做运动门控：直行时把 yaw 角速度清零会让 FAST-LIO 失去转向观测；
        #   3. 加速度原样透传（FAST-LIO 自己按 acc_unit_scale=G/mean|a| 归一化，见
        #      IMU_Processing.hpp:204），所以既不要乘 acc_scale，也不要换成 m/s²。
        self.publish_raw_axes = bool(
            self.declare_parameter("publish_raw_axes", True).value
        )
        self.raw_axes_topic = str(
            self.declare_parameter("raw_axes_topic", "/rslidar_imu_calibrated").value
        )
        # 空 = 保留输入帧名；填了就覆盖（FAST-LIO 不查 TF，填不填都不影响）。
        self.raw_axes_frame = str(self.declare_parameter("raw_axes_frame", "").value)
        # 原始轴序下零偏该落在哪一轴、乘什么符号：由上面的轴映射自动推出，不用手填。
        # 输出 z 轴 = sign_z * 输入[axis_map_z]，且 gyro_out[2] -= gyro_bias_z，
        # 等价于让 输入[axis_map_z] -= gyro_bias_z / sign_z。
        self._raw_bias_index = _AXIS_INDEX[self.axis_map[2]]
        self._raw_bias_sign = 1.0 if self.sign[2] >= 0.0 else -1.0

        # rslidar 不发 orientation，但 robot_localization 的加速度测量雅可比是恒等
        # （ekf.cpp 的 state_to_measurement_subset 直接赋 1），ax/ay/az 不会反向修正
        # roll/pitch，只靠陀螺积分会让姿态随零偏漂移、把去重力带偏、位置积分飞掉。
        # 这里直接从重力比力估 roll/pitch 填进 orientation，让 EKF 对姿态可观。
        self.publish_orientation = bool(
            self.declare_parameter("publish_orientation", True).value
        )
        # roll/pitch 由重力估计的可信度（rad²）。静置时准、运动时被线加速度污染，
        # 用这个协方差告诉 EKF 别过度信任。yaw 重力估不出来，协方差置很大（未知）。
        self.orientation_cov = float(self.declare_parameter("orientation_cov", 0.001).value)
        self.yaw_cov = float(self.declare_parameter("yaw_cov", 1.0e6).value)

        # 运动门控：陀螺 z 轴零偏会让 yaw 在直行/无转向指令时持续积分漂移（无绝对航向参考），
        # 而轮速 odom 此时 vyaw≈0 更可信。订阅 cmd_vel，只有 |angular.z| 超过阈值（有转向指令）
        # 才放行陀螺 yaw 角速度，否则清零，让 EKF 用轮速的 vyaw≈0 锚定直行航向。
        # roll/pitch 仍由重力 orientation 锚定（不漂），且这里只清零 yaw 角速度，保留
        # vroll/vpitch 供坡道过渡平滑。
        self.enable_motion_gate = bool(self.declare_parameter("enable_motion_gate", True).value)
        self.motion_angular_threshold = float(
            self.declare_parameter("motion_angular_threshold", 0.03).value
        )
        self.cmd_vel_topic = str(self.declare_parameter("cmd_vel_topic", "/cmd_vel").value)

        if sorted(self.axis_map) != ["x", "y", "z"]:
            raise ValueError(
                f"axis_map 必须是 x/y/z 的一次置换，当前为 {self.axis_map}"
            )

        self._log_axis_config()

        # 订阅用 best_effort 匹配 rslidar；发布用 reliable 兼容 robot_localization 任意订阅 QoS。
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.sub = self.create_subscription(Imu, self.input_topic, self._on_imu, sub_qos)
        self.pub = self.create_publisher(Imu, self.output_topic, pub_qos)

        # 方案1：给 FAST-LIO 用的「原始轴序 + 已校零偏/刻度」那一路。
        # 用 reliable 发布，因为 FAST-LIO 的 imu 订阅是 best_effort（reliable 发布者
        # 同时兼容两种订阅者，反之不兼容）。
        self.raw_pub = None
        if self.publish_raw_axes:
            self.raw_pub = self.create_publisher(Imu, self.raw_axes_topic, pub_qos)

        # cmd_vel 仅用于运动门控（判断是否有转向指令）。cmd_vel 未到达时按「直行」处理
        # （清零 yaw 角速度），这是安全的兜底：此时本来也没有转向指令。
        self._latest_cmd_angz = 0.0
        if self.enable_motion_gate:
            cmd_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            self.cmd_vel_sub = self.create_subscription(
                Twist, self.cmd_vel_topic, self._on_cmd_vel, cmd_qos
            )

        self.get_logger().info(
            f"订阅 {self.input_topic}(best_effort) -> 发布 {self.output_topic}(reliable, frame={self.output_frame})"
        )
        if self.publish_raw_axes:
            axis_name = ["x", "y", "z"][self._raw_bias_index]
            self.get_logger().info(
                f"方案1：另发 {self.raw_axes_topic} 给 FAST-LIO（原始轴序、原时间戳、acc 仍为 g；"
                f"只做 gyro_scale={self.gyro_scale} 和 输入.{axis_name} -= "
                f"{self.gyro_bias_z / self._raw_bias_sign:.6f}）"
            )
        if self.enable_motion_gate:
            self.get_logger().info(
                f"运动门控开：|{self.cmd_vel_topic} angular.z| < {self.motion_angular_threshold} rad/s 时清零陀螺 yaw"
            )

    def _log_axis_config(self) -> None:
        names = ["x", "y", "z"]
        mapping = [
            f"{names[out]}{'' if s >= 0 else '=-'}<{src}"
            for out, (src, s) in enumerate(zip(self.axis_map, self.sign))
        ]
        self.get_logger().info(f"轴映射: {', '.join(mapping)}")

    def _remap(self, vec) -> list:
        out = [0.0, 0.0, 0.0]
        for out_axis in range(3):
            src_axis = _AXIS_INDEX[self.axis_map[out_axis]]
            out[out_axis] = self.sign[out_axis] * vec[src_axis]
        return out

    def _fill_covariance(self, diag: float) -> list:
        cov = [0.0] * 9
        for i in range(3):
            cov[i * 3 + i] = diag
        return cov

    def _on_cmd_vel(self, msg: Twist) -> None:
        # 只记录转向角速度指令，供 _on_imu 判断是否有转向。
        self._latest_cmd_angz = msg.angular.z

    def _on_imu(self, msg: Imu) -> None:
        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg() if self.use_system_time else msg.header.stamp
        out.header.frame_id = self.output_frame

        gyro_in = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        acc_in = [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
        gyro_out = [self.gyro_scale * v for v in self._remap(gyro_in)]
        acc_out = [self.acc_scale * v for v in self._remap(acc_in)]

        # 先减 yaw 陀螺零偏，再运动门控：保证静止时即使门控关掉也输出 ≈ 0。
        gyro_out[2] -= self.gyro_bias_z

        # 运动门控：直行/无转向指令（|cmd_vel angular.z| 低于阈值）时清零 yaw 角速度，抑制陀螺零偏漂 yaw。
        if self.enable_motion_gate and abs(self._latest_cmd_angz) < self.motion_angular_threshold:
            gyro_out[2] = 0.0

        out.angular_velocity.x = gyro_out[0]
        out.angular_velocity.y = gyro_out[1]
        out.angular_velocity.z = gyro_out[2]
        out.linear_acceleration.x = acc_out[0]
        out.linear_acceleration.y = acc_out[1]
        out.linear_acceleration.z = acc_out[2]

        out.angular_velocity_covariance = self._fill_covariance(self.gyro_cov)
        out.linear_acceleration_covariance = self._fill_covariance(self.acc_cov)

        if self.publish_orientation:
            qx, qy, qz, qw = _gravity_to_orientation(acc_out)
            out.orientation.x = qx
            out.orientation.y = qy
            out.orientation.z = qz
            out.orientation.w = qw
            cov = self._fill_covariance(0.0)
            cov[0] = self.orientation_cov  # roll
            cov[4] = self.orientation_cov  # pitch
            cov[8] = self.yaw_cov           # yaw 未知
            out.orientation_covariance = cov
        else:
            # 不发 orientation 时置无效，EKF 只用 gyro+acc。
            out.orientation_covariance[0] = -1.0

        self.pub.publish(out)

        # 方案1：同一帧 IMU 再发一路给 FAST-LIO（原始轴序 + 已校零偏/刻度）。
        if self.raw_pub is not None:
            self.raw_pub.publish(self._build_raw_axes_msg(msg, gyro_in, acc_in))

    def _build_raw_axes_msg(self, msg: Imu, gyro_in, acc_in) -> Imu:
        """原始轴序 + 已校零偏/刻度，专供 FAST-LIO（方案1）。

        只动陀螺：raw[i] = gyro_scale·in[i]，并在零偏所在轴再减 gyro_bias_z/sign。
        加速度原样透传——单位仍是 g，FAST-LIO 自己按 acc_unit_scale=G/mean|a| 归一化；
        若在这里乘了 acc_scale，FAST-LIO 会算出 scale≈1、加速度被放大 9.8 倍。

        三条与 /imu/data 的关键差别（缺一不可）：
          - 时间戳用原始 msg.header.stamp（与点云同一雷达时钟域，FAST-LIO 靠它同步）；
          - 不做运动门控（直行清零 yaw 角速度会让 FAST-LIO 失去转向观测）；
          - 不发 orientation（FAST-LIO 不用）。
        """
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.raw_axes_frame or msg.header.frame_id

        gyro_raw = [self.gyro_scale * v for v in gyro_in]
        gyro_raw[self._raw_bias_index] -= self.gyro_bias_z / self._raw_bias_sign

        out.angular_velocity.x = gyro_raw[0]
        out.angular_velocity.y = gyro_raw[1]
        out.angular_velocity.z = gyro_raw[2]
        out.linear_acceleration.x = acc_in[0]
        out.linear_acceleration.y = acc_in[1]
        out.linear_acceleration.z = acc_in[2]

        out.angular_velocity_covariance = self._fill_covariance(self.gyro_cov)
        out.linear_acceleration_covariance = self._fill_covariance(self.acc_cov)
        # orientation 无效标记（FAST-LIO 不读，只是别让下游误以为是单位四元数）。
        out.orientation.w = 1.0
        out.orientation_covariance[0] = -1.0
        return out


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuRepublishNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
