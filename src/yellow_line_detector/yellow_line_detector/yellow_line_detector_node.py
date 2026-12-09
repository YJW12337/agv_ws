"""ROS2 node: detect a yellow guide line in the RGB stream.

Publishes:
  ~/detected       std_msgs/Bool
  ~/metrics        std_msgs/Float32MultiArray
                   [detected(0/1), offset_norm, angle_deg, x_at_ref_px,
                    area_px, centroid_x, centroid_y]
  ~/debug_image    sensor_msgs/Image   (bgr8, ROI + mask overlay + fitted line)
  ~/mask           sensor_msgs/Image   (mono8, ROI-sized)
  ~/lines          std_msgs/Float32MultiArray
                   [n, (offset_norm, angle_deg, x_at_ref_px, area_px,
                        z_b_m, x_b_m, z_m_m, x_m_m, y_bottom_px) * n]
                   第 5~8 个是「底行/中间行」两点的深度反投影 (相机光学系, x 右 z 前)；
                   深度无效时为 0（需要 enable_depth 且 depth 已配准到彩色）。
                   最后一个 y_bottom_px 是可见段最低行（全图行号，旧版消息没有该字段）。

All detector fields are ROS parameters and can be tuned live, e.g.:
  ros2 param set /yellow_line_detector h_min 18
  ros2 param set /yellow_line_detector roi_top_ratio 0.55

Service ~/save_sample (std_srvs/Trigger) dumps the latest raw frame,
threshold mask and overlay into debug_dir for offline threshold tuning.
"""

import os
import time

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import Trigger
from cv_bridge import CvBridge

from yellow_line_detector.line_detector import (
    DetectorConfig, annotate, detect_yellow_line, detect_yellow_lines)


class YellowLineDetectorNode(Node):
    PARAM_DEFAULTS = {
        'h_min': 16, 'h_max': 40,
        's_min': 70, 's_max': 255,
        'v_min': 70, 'v_max': 255,
        'roi_top_ratio': 0.45,
        'min_area': 300,
        'process_scale': 1.0,
        'blur_ksize': 5,
        'morph_ksize': 5,
    }

    def __init__(self):
        super().__init__('yellow_line_detector')
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('process_rate_hz', 0.0)  # 0 = every frame
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('publish_mask', False)
        self.declare_parameter('debug_dir', '/tmp/yellow_line_samples')
        # ---- 深度辅助（可选）：把黄线像素反投影成相机系 3D 点 ----
        # 需要相机以 depth_registration:=true 启动（深度已配准到彩色图），
        # 否则深度像素与彩色像素不对应，本功能会自动只报 0。
        # 2026-11-25 用户要求：默认用深度判断黄线位置/距离。
        # 安全门：`depth_require_color_frame`（默认 true）要求深度 camera_info 的
        # frame_id 与彩色 camera_info 相同 —— 相机 `depth_registration:=true` 时两者
        # 都是 camera_color_optical_frame；没配准时帧名不同，会自动退回几何模型
        # （此时 `~/lines` 深度字段为 0，避让节点用 640×480+h 的模型兜底）。
        self.declare_parameter('enable_depth', True)
        self.declare_parameter('depth_require_color_frame', True)
        self.declare_parameter('color_info_topic', '/camera/color/camera_info')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/depth/camera_info')
        self.declare_parameter('depth_scale_m', 0.001)      # Y11/16UC1: 毫米 -> 米
        self.declare_parameter('depth_window_px', 5)
        self.declare_parameter('depth_timeout_sec', 0.4)
        # 采样行（图像高度比例）：Astra Mini Pro 在 USB2 上实测——底行以下是近场盲区
        # （rows ≥465 有效深度 0%）、远地板（rows <310）也基本无效，可用带大约是
        # rows 350~445（地面 0.9~1.6 m，有效率 ~87%）。所以两点采样取 0.90H / 0.75H。
        self.declare_parameter('depth_near_row_frac', 0.90)   # 近采样行（占图高比例）
        self.declare_parameter('depth_far_row_frac', 0.75)    # 远采样行（占图高比例）
        for name, value in self.PARAM_DEFAULTS.items():
            self.declare_parameter(name, value)

        self.cfg = DetectorConfig()
        self._load_cfg_from_params()
        self.add_on_set_parameters_callback(self._on_param_update)

        self.bridge = CvBridge()
        self._last_proc = 0.0
        self._latest_bgr = None
        self._latest_res = None
        self._latest_vis = None
        self._depth = None          # 最近一帧深度 (numpy, 与彩色同像素坐标)
        self._depth_stamp = 0.0
        self._fx = self._cx = self._fy = self._cy = None
        self._depth_info_frame = ''
        self._color_info_frame = ''
        self._depth_announced = False
        # 深度订阅始终建立（enable_depth 只在 _on_image 里决定是否使用/发布），
        # 这样配准好的相机上线后可以直接在线打开，不用重启节点。
        self.create_subscription(
            Image, self.get_parameter('depth_topic').value,
            self._on_depth, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self._on_camera_info, 10)
        self.create_subscription(
            CameraInfo, self.get_parameter('color_info_topic').value,
            self._on_color_info, 10)

        color_topic = self.get_parameter('color_topic').value
        self.create_subscription(Image, color_topic, self._on_image, qos_profile_sensor_data)

        self.pub_detected = self.create_publisher(Bool, '~/detected', 10)
        self.pub_metrics = self.create_publisher(Float32MultiArray, '~/metrics', 10)
        self.pub_debug = self.create_publisher(Image, '~/debug_image', 1)
        self.pub_mask = self.create_publisher(Image, '~/mask', 1)
        # 多线输出（过道两侧各一条时全给出来），供避让按“车道中心”决策。
        self.pub_lines = self.create_publisher(Float32MultiArray, '~/lines', 10)

        self.srv_save = self.create_service(Trigger, '~/save_sample', self._on_save_sample)

        prefix = '/' + self.get_name() if self.get_namespace() == '/' else self.get_namespace() + '/' + self.get_name()
        self.get_logger().info(
            f'listening on {color_topic}, publishing {prefix}/... '
            f'(debug={self.get_parameter("publish_debug").value})')

    # ---------------------------------------------------------------- params
    def _load_cfg_from_params(self):
        for name in self.PARAM_DEFAULTS:
            setattr(self.cfg, name, self.get_parameter(name).value)

    def _on_param_update(self, params):
        for p in params:
            if p.name in self.PARAM_DEFAULTS:
                setattr(self.cfg, p.name, p.value)
                self.get_logger().info(f'param {p.name} -> {p.value}')
        return SetParametersResult(successful=True)

    # --------------------------------------------------------------- callbacks
    def _on_image(self, msg):
        rate = self.get_parameter('process_rate_hz').value
        if rate and rate > 0.0:
            now = time.monotonic()
            if now - self._last_proc < 1.0 / rate:
                return
            self._last_proc = now

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001 - report bad encodings, keep node alive
            self.get_logger().warn(f'image conversion failed: {exc}', throttle_duration_sec=2.0)
            return

        res = detect_yellow_line(bgr, self.cfg)

        self.pub_detected.publish(Bool(data=res.detected))
        metrics = Float32MultiArray()
        cx, cy = res.centroid_px
        metrics.data = [
            float(res.detected), float(res.offset_norm), float(res.angle_deg),
            float(res.x_at_ref_px), float(res.area_px), float(cx), float(cy),
        ]
        self.pub_metrics.publish(metrics)

        # [n, (offset_norm, angle_deg, x_at_ref_px, area_px, z_b, x_b, z_m, x_m, y_bottom_px) * n]
        lines = detect_yellow_lines(bgr, self.cfg, max_lines=4)
        ld = [float(len(lines))]
        for r in lines:
            ld += [float(r.offset_norm), float(r.angle_deg),
                   float(r.x_at_ref_px), float(r.area_px)]
            z_b = x_b = z_m = x_m = 0.0
            depth_ok = self._depth_ok()
            if depth_ok and not self._depth_announced:
                self._depth_announced = True
                self.get_logger().info(
                    f'深度已启用: frame={self._depth_info_frame} '
                    f'fx={self._fx:.1f} cx={self._cx:.1f}')
            if depth_ok:
                m3 = self._line_metric(r, bgr.shape[0])
                if m3 is not None:
                    z_b, x_b, z_m, x_m = m3
            ld += [float(z_b), float(x_b), float(z_m), float(x_m)]
            # 可见段最低行（全图行号）：避让节点据此只让「真正到达近场」的线参与推
            ld += [float(getattr(r, 'y_bottom_px', -1))]
        self.pub_lines.publish(Float32MultiArray(data=ld))

        vis = None
        if self.get_parameter('publish_debug').value:
            vis = annotate(bgr, res, self.cfg)
            self.pub_debug.publish(self.bridge.cv2_to_imgmsg(vis, encoding='bgr8'))
        if self.get_parameter('publish_mask').value and res.mask is not None:
            self.pub_mask.publish(self.bridge.cv2_to_imgmsg(res.mask, encoding='mono8'))

        self._latest_bgr = bgr
        self._latest_res = res
        self._latest_vis = vis

    # ------------------------------------------------------------- depth
    def _on_depth(self, msg):
        try:
            d = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'depth conversion failed: {exc}',
                                   throttle_duration_sec=2.0)
            return
        self._depth = d
        self._depth_stamp = time.monotonic()

    def _on_camera_info(self, msg):
        self._depth_info_frame = msg.header.frame_id
        k = list(msg.k)
        if len(k) >= 6 and k[0] > 0.0 and k[4] > 0.0:
            self._fx, self._cx, self._fy, self._cy = k[0], k[2], k[4], k[5]

    def _on_color_info(self, msg):
        self._color_info_frame = msg.header.frame_id

    def _depth_ok(self):
        """深度是否可以用于判断：开关打开 + （可选）深度与彩色已配准（帧名一致）。"""
        if not self.get_parameter('enable_depth').value:
            return False
        if not self.get_parameter('depth_require_color_frame').value:
            return True
        return bool(self._depth_info_frame) and \
            self._depth_info_frame == self._color_info_frame

    def _depth_look(self, u, v):
        """(u,v) 附近小窗口的深度中位 (米)。线本身无效时往两侧找一点。返回 (z, u_used) 或 None。"""
        d = self._depth
        if d is None or self._fx is None:
            return None
        if time.monotonic() - self._depth_stamp > float(
                self.get_parameter('depth_timeout_sec').value):
            return None
        scale = float(self.get_parameter('depth_scale_m').value)
        H, W = d.shape[:2]
        k = max(0, int(self.get_parameter('depth_window_px').value) // 2)
        vi = int(round(v))
        if vi < k or vi >= H - k:
            vi = min(max(vi, k), H - k - 1)
        for du in (0, -8, 8, -16, 16):
            ui = int(round(u)) + du
            if ui < k or ui >= W - k:
                continue
            win = np.asarray(d[vi - k:vi + k + 1, ui - k:ui + k + 1], dtype='f8')
            win = win[np.isfinite(win) & (win > 0)]
            if win.size == 0:
                continue
            z = float(np.median(win)) * scale
            if 0.05 < z < 8.0:
                return (z, float(ui))
        return None

    def _line_metric(self, r, H):
        """把一条线用深度反投影成相机系两点（近行/远行）：返回 (z_b, x_b, z_m, x_m) 或 None。

        ！注意：采样列的 x(u) 必须按拟合线在该行的位置算（x_b 是底行外推值，
        v≠H−1 时不能直接拿 x_b 当该行坐标），列按 u(v)=x_ref+tan(angle)·(v−(H−1))。
        该列如果恰好压在黄漆上（反光→无效），_depth_look 会自动往旁边找地面深度，
        深度仍按该行地面算即可（地面在同一行近似等距）。
        """
        slope = float(np.tan(np.radians(r.angle_deg)))
        ref = H - 1

        def u_at(v):
            return r.x_at_ref_px + slope * (v - ref)

        # 固定比例采样行：近行 0.90H、远行 0.75H（近行无效时往上找有效行）。
        vn = int(round(float(self.get_parameter('depth_near_row_frac').value) * ref))
        got = None
        for dv in (0, 4, 8, 12, 18, 26, 36):   # 近行无效 → 往远一点(行号减小)找
            v = vn - dv
            if v < 0:
                break
            got = self._depth_look(u_at(v), v)
            if got is not None:
                vn = v
                break
        if got is None:
            return None
        zb = got[0]
        xb = (u_at(vn) - self._cx) * zb / self._fx
        # 远行同样用固定比例，离近行太近时只返回近点（外推两点就没有意义）。
        vf = int(round(float(self.get_parameter('depth_far_row_frac').value) * ref))
        vf = min(vf, vn - 12)
        if vf >= vn - 2:
            return (zb, xb, 0.0, 0.0)
        got2 = self._depth_look(u_at(vf), vf)
        if got2 is None:
            return (zb, xb, 0.0, 0.0)
        zm = got2[0]
        xm = (u_at(vf) - self._cx) * zm / self._fx
        return (zb, xb, zm, xm)

    def _on_save_sample(self, request, response):
        if self._latest_bgr is None:
            response.success = False
            response.message = 'no frame received yet'
            return response
        out_dir = self.get_parameter('debug_dir').value
        os.makedirs(out_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        raw_path = os.path.join(out_dir, f'raw_{stamp}.png')
        cv2.imwrite(raw_path, self._latest_bgr)
        saved = [raw_path]
        if self._latest_vis is not None:
            vis_path = os.path.join(out_dir, f'overlay_{stamp}.png')
            cv2.imwrite(vis_path, self._latest_vis)
            saved.append(vis_path)
        response.success = True
        response.message = f'saved: {", ".join(saved)} (detected={self._latest_res.detected})'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = YellowLineDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
