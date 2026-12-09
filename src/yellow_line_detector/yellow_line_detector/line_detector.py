"""Yellow line detection core (pure OpenCV / numpy, no ROS dependency).

Kept separate from the ROS node so it can be unit-tested offline against
synthetic images.
"""

from dataclasses import dataclass, field
import numpy as np
import cv2


@dataclass
class DetectorConfig:
    # OpenCV HSV ranges: H in [0, 179], S/V in [0, 255].
    # Pure yellow is H=30. Real paint under indoor light usually lands in 18~38.
    h_min: int = 16
    h_max: int = 40
    s_min: int = 70
    s_max: int = 255
    v_min: int = 70
    v_max: int = 255
    # Only look at the bottom part of the image (the ground in front of the robot).
    # 0.45 -> use rows [0.45*H, H).
    roi_top_ratio: float = 0.45
    # Minimum blob area in processed-image pixels. Below this -> not detected.
    min_area: int = 300
    # Downscale before thresholding to save CPU on Jetson (1.0 = no scaling).
    process_scale: float = 1.0
    # Blur kernel for noise suppression (odd, >=1).
    blur_ksize: int = 5
    # Morphology kernel size for open/close.
    morph_ksize: int = 5


@dataclass
class DetectorResult:
    detected: bool = False
    offset_norm: float = 0.0       # line x at the bottom row, -1 (left) .. +1 (right)
    angle_deg: float = 0.0         # 0 = line points straight up in the image
    x_at_ref_px: float = -1.0      # line x at the bottom row, full-resolution pixels
    # 可见段最低行的全图行号（-1 = 未知）。避让节点用它判断这条线是否真的到了近场：
    # 远处碎片（靠近消失点）也有一条拟合线，但它没到车脚下，底行 offset 和 lat 都是外推出来的。
    y_bottom_px: int = -1
    area_px: int = 0               # area of the accepted blob, full-resolution pixels
    centroid_px: tuple = (-1.0, -1.0)  # (x, y) full-resolution
    mask: np.ndarray = field(default=None, repr=False)  # uint8 mask, full-res


def detect_yellow_line(bgr: np.ndarray, cfg: DetectorConfig) -> DetectorResult:
    """Detect the yellow guide line in a BGR frame.

    Steps: ground ROI -> optional downscale -> blur -> HSV threshold ->
    morphology -> largest blob -> line fit -> offset/angle.
    """
    out = DetectorResult()
    if bgr is None or bgr.ndim != 3:
        return out

    mask, w, h, y0, scale = _yellow_mask(bgr, cfg)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return out

    largest = max(contours, key=cv2.contourArea)
    res = _result_from_contour(
        largest, mask, w, h, y0, scale, cfg.min_area, with_mask=True)
    if res is None:
        return out
    return res


def _result_from_contour(contour, mask, w, h, y0, scale, min_area, with_mask=False):
    """把单个 blob 拟合成线，返回 DetectorResult（面积不够返回 None）。"""
    res = DetectorResult()
    area_work = float(cv2.contourArea(contour))
    # Area normalisation so min_area means the same thing at any process_scale.
    area_full = area_work / (scale * scale)
    if area_full < min_area:
        return None
    pts = contour.reshape(-1, 2).astype(np.float32)
    if len(pts) < 2:
        return None
    vx, vy, x0, y0p = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    if abs(vy) < 1e-6:
        vx, vy = float(vx), 1e-6
    if vy < 0:  # make the direction point down the image
        vx, vy = -vx, -vy
    roi_h_work = mask.shape[0]
    ref_y_work = roi_h_work - 1
    x_at_ref_full = (x0 + vx * (ref_y_work - y0p) / vy) / scale
    if not np.isfinite(x_at_ref_full):
        return None
    angle_deg = float(np.degrees(np.arctan2(vx, vy)))
    cx, cy = np.mean(pts, axis=0)
    res.detected = True
    res.y_bottom_px = int(round(y0 + float(pts[:, 1].max()) / scale))
    res.offset_norm = float((x_at_ref_full - w * 0.5) / (w * 0.5))
    res.angle_deg = angle_deg
    res.x_at_ref_px = float(x_at_ref_full)
    res.area_px = int(area_full)
    res.centroid_px = (float(cx / scale), float(y0 + cy / scale))
    if with_mask:
        res.mask = cv2.resize(mask, (w, h - y0), interpolation=cv2.INTER_NEAREST)
    return res


def _yellow_mask(bgr, cfg):
    """ROI + 下采样 + 模糊 + HSV 阈值 + 形态学，返回 (mask, w, h, y0, scale)。"""
    h, w = bgr.shape[:2]
    y0 = int(max(0, min(h - 1, round(cfg.roi_top_ratio * h))))
    roi = bgr[y0:h, 0:w]
    scale = float(cfg.process_scale) if cfg.process_scale else 1.0
    if scale != 1.0:
        roi = cv2.resize(roi, (int(round(w * scale)), int(round((h - y0) * scale))),
                         interpolation=cv2.INTER_AREA)
    if cfg.blur_ksize and cfg.blur_ksize > 1:
        k = int(cfg.blur_ksize) | 1
        roi = cv2.GaussianBlur(roi, (k, k), 0)
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv,
        np.array([cfg.h_min, cfg.s_min, cfg.v_min], dtype=np.uint8),
        np.array([cfg.h_max, cfg.s_max, cfg.v_max], dtype=np.uint8),
    )
    if cfg.morph_ksize and cfg.morph_ksize > 1:
        k = int(cfg.morph_ksize) | 1
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask, w, h, y0, scale


def detect_yellow_lines(bgr: np.ndarray, cfg: DetectorConfig, max_lines: int = 4):
    """检测**所有**黄线（左右各一条时全给出来），按图像 x 从左到右排序。

    单线检测只会取面积最大的 blob——过道两侧都有线时会在两条之间来回跳，
    这正是 2026-11-20 那次 offset_norm 一直饱和在 ±1 的原因之一。
    """
    if bgr is None or bgr.ndim != 3:
        return []
    mask, w, h, y0, scale = _yellow_mask(bgr, cfg)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    results = []
    for c in contours:
        r = _result_from_contour(c, mask, w, h, y0, scale, cfg.min_area)
        if r is not None:
            results.append(r)
    results.sort(key=lambda r: r.offset_norm)
    return results[:max_lines]


def annotate(bgr: np.ndarray, res: DetectorResult, cfg: DetectorConfig) -> np.ndarray:
    """Draw ROI, mask overlay and fitted line on the frame (for debug_image)."""
    vis = bgr.copy()
    h, w = vis.shape[:2]
    y0 = int(max(0, min(h - 1, round(cfg.roi_top_ratio * h))))
    cv2.line(vis, (0, y0), (w - 1, y0), (255, 0, 0), 2)

    if res.mask is not None:
        roi = vis[y0:h]
        mask3 = cv2.cvtColor(res.mask, cv2.COLOR_GRAY2BGR)
        roi[mask3[:, :, 1] > 0] = (0.5 * roi[mask3[:, :, 1] > 0] + 0.5 * np.array([0, 255, 255])).astype(np.uint8)
        vis[y0:h] = roi

    if res.detected:
        # Fitted line drawn through the blob centroid at the detected angle.
        cx, cy = res.centroid_px
        L = h
        th = np.radians(res.angle_deg)
        dx, dy = np.sin(th), np.cos(th)
        p1 = (int(cx - dx * L), int(cy - dy * L))
        p2 = (int(cx + dx * L), int(cy + dy * L))
        cv2.line(vis, p1, p2, (0, 255, 255), 2)
        cv2.circle(vis, (int(res.x_at_ref_px), h - 1), 6, (0, 0, 255), -1)
        text = f"offset={res.offset_norm:+.2f} angle={res.angle_deg:+.1f}deg area={res.area_px}"
        color = (0, 255, 0)
    else:
        text = "no yellow line"
        color = (0, 0, 255)

    cv2.putText(vis, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    return vis
