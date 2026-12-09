#!/usr/bin/env python3
"""Record RGB frames from a ROS image topic to PNG files (for offline tuning).

Examples:
  # positives: point the camera at the yellow line, move it around slowly
  python3 tools/record_frames.py --output /data/yellow/positive --rate 5 --duration 60

  # negatives: same lighting, no line / other yellow objects / motion blur
  python3 tools/record_frames.py --output /data/yellow/negative --rate 5 --duration 60

Tips:
  * Record with the SAME exposure / white-balance settings you will deploy with.
  * Vary distance, viewing angle, lighting and partial occlusion.
  * Include hard negatives: other yellow objects, warm/incandescent light,
    polished floor reflections, the line out of frame.
"""

import argparse
import os
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from yellow_line_detector.line_detector import DetectorConfig, annotate, detect_yellow_line  # noqa: E402


def _opencv_has_gui():
    """True if this OpenCV build was compiled with a highgui backend."""
    try:
        info = cv2.getBuildInformation()
        for line in info.splitlines():
            if line.strip().startswith('GUI:'):
                backend = line.split(':', 1)[1].strip().upper()
                return backend not in ('NONE', '')
    except Exception:  # noqa: BLE001
        pass
    return False


class FrameRecorder(Node):
    def __init__(self, args):
        super().__init__('yellow_line_recorder')
        self.output = args.output
        self.period = 1.0 / args.rate if args.rate and args.rate > 0 else 0.0
        self.duration = args.duration
        self.prefix = args.prefix
        self.bridge = CvBridge()
        self.count = 0
        self.done = False
        self._last = 0.0
        self._start = time.monotonic()
        self._window = 'yellow_line_recorder'
        self._preview = args.preview or args.preview_detection
        self._preview_detection = args.preview_detection
        has_display = bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
        has_gui = _opencv_has_gui()
        self._preview_ok = self._preview and has_display and has_gui
        if self._preview and not self._preview_ok:
            if not has_display:
                reason = 'no DISPLAY/WAYLAND_DISPLAY'
            else:
                reason = f'this OpenCV has no GUI support ({cv2.__version__} at {cv2.__file__})'
            self.get_logger().warn(
                f'preview disabled: {reason}. '
                'Use "ros2 run rqt_image_view rqt_image_view /camera/color/image_raw" '
                'in another terminal, or run this script with /usr/bin/python3.')
        self._cfg = DetectorConfig(
            h_min=args.h_min, h_max=args.h_max,
            s_min=args.s_min, v_min=args.v_min,
            roi_top_ratio=args.roi_top_ratio, min_area=args.min_area)

        os.makedirs(self.output, exist_ok=True)
        self.create_subscription(Image, args.topic, self._on_image, qos_profile_sensor_data)
        self.get_logger().info(f'recording {args.topic} -> {self.output} '
                               f'(rate={args.rate or "all"} fps, preview={self._preview_ok})')

    def _on_image(self, msg):
        now = time.monotonic()
        if self.duration > 0 and now - self._start > self.duration:
            self.done = True
            return
        if self.period and now - self._last < self.period:
            return
        self._last = now
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'conversion failed: {exc}')
            return
        name = f'{self.prefix}{self.count:05d}.png'
        cv2.imwrite(os.path.join(self.output, name), bgr)
        self.count += 1
        if self.count % 20 == 0:
            self.get_logger().info(f'saved {self.count} frames')
        self._show_preview(bgr)

    def _show_preview(self, bgr):
        if not self._preview_ok:
            return
        try:
            if self._preview_detection:
                res = detect_yellow_line(bgr, self._cfg)
                vis = annotate(bgr, res, self._cfg)
                status = 'LINE OK' if res.detected else 'NO LINE'
                color = (0, 255, 0) if res.detected else (0, 0, 255)
            else:
                vis = bgr.copy()
                status = ''
                color = (0, 255, 0)
            cv2.putText(vis, f'saved={self.count} {status}', (10, vis.shape[0] - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            cv2.imshow(self._window, vis)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.done = True
        except cv2.error as exc:
            self.get_logger().warn(f'preview failed ({exc}); continuing headless')
            self._preview_ok = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/camera/color/image_raw')
    ap.add_argument('--output', required=True)
    ap.add_argument('--rate', type=float, default=5.0, help='frames per second to save (0 = every frame)')
    ap.add_argument('--duration', type=float, default=0.0, help='seconds to record (0 = until Ctrl-C)')
    ap.add_argument('--prefix', default='frame_')
    ap.add_argument('--preview', action='store_true',
                    help='show frames in an OpenCV window while recording (q = stop)')
    ap.add_argument('--preview-detection', action='store_true',
                    help='preview with the current detector overlay (implies --preview)')
    ap.add_argument('--h-min', type=int, default=16)
    ap.add_argument('--h-max', type=int, default=40)
    ap.add_argument('--s-min', type=int, default=70)
    ap.add_argument('--v-min', type=int, default=70)
    ap.add_argument('--roi-top-ratio', type=float, default=0.45)
    ap.add_argument('--min-area', type=int, default=300)
    args = ap.parse_args()

    rclpy.init()
    node = FrameRecorder(args)
    deadline = time.monotonic() + args.duration if args.duration > 0 else None
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            if deadline is not None and time.monotonic() > deadline:
                if node.count == 0:
                    node.get_logger().warn('no frames received: is the camera publishing?')
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(f'done, {node.count} frames in {args.output}')
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
