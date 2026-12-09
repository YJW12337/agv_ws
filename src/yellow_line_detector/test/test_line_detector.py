"""Offline tests for the yellow line detector core (no camera / no ROS needed)."""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yellow_line_detector.line_detector import DetectorConfig, annotate, detect_yellow_line  # noqa: E402

W, H = 640, 480
GROUND_GRAY = (80, 80, 80)
YELLOW_BGR = (0, 255, 255)


def make_frame(line_pts=None, width=18):
    frame = np.full((H, W, 3), GROUND_GRAY, dtype=np.uint8)
    if line_pts is not None:
        cv2.line(frame, line_pts[0], line_pts[1], YELLOW_BGR, width)
    return frame


def test_vertical_centered_line():
    frame = make_frame(((W // 2, H), (W // 2, int(H * 0.55))))
    res = detect_yellow_line(frame, DetectorConfig())
    assert res.detected
    assert abs(res.offset_norm) < 0.02
    assert abs(res.angle_deg) < 1.0
    assert abs(res.x_at_ref_px - W / 2) < 3


def test_line_shifted_right():
    x = int(W * 0.75)
    frame = make_frame(((x, H), (x, int(H * 0.55))))
    res = detect_yellow_line(frame, DetectorConfig())
    assert res.detected
    assert 0.45 < res.offset_norm < 0.55


def test_slanted_line_angle():
    # Bottom x=400, top x=320: line leans right as it comes toward the robot.
    # 80 px horizontal over 240 px vertical -> atan(1/3) = 18.4 deg, positive.
    frame = np.full((H, W, 3), GROUND_GRAY, dtype=np.uint8)
    cv2.line(frame, (400, H), (320, int(H * 0.5)), YELLOW_BGR, 18)
    res = detect_yellow_line(frame, DetectorConfig())
    assert res.detected
    assert 15.0 < res.angle_deg < 22.0
    assert res.offset_norm > 0.1


def test_no_yellow():
    frame = make_frame(None)
    res = detect_yellow_line(frame, DetectorConfig())
    assert not res.detected


def test_small_blob_rejected():
    frame = np.full((H, W, 3), GROUND_GRAY, dtype=np.uint8)
    cv2.circle(frame, (320, 400), 4, YELLOW_BGR, -1)  # ~50 px area
    res = detect_yellow_line(frame, DetectorConfig(min_area=300))
    assert not res.detected


def test_process_scale_keeps_metrics():
    frame = make_frame(((W // 2, H), (W // 2, int(H * 0.55))))
    cfg = DetectorConfig(process_scale=0.5)
    res = detect_yellow_line(frame, cfg)
    assert res.detected
    assert abs(res.offset_norm) < 0.02
    assert abs(res.x_at_ref_px - W / 2) < 6


def test_annotate_runs():
    frame = make_frame(((W // 2, H), (W // 2, int(H * 0.55))))
    cfg = DetectorConfig()
    res = detect_yellow_line(frame, cfg)
    vis = annotate(frame, res, cfg)
    assert vis.shape == frame.shape
