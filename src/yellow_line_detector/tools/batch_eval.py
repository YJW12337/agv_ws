#!/usr/bin/env python3
"""Run the yellow line detector over a folder of images and report results.

Usage:
  python3 tools/batch_eval.py --input /data/yellow/positive --save-overlays
  python3 tools/batch_eval.py --input /data/yellow/pos --h-min 18 --s-min 90

Outputs report.csv (one row per image) and, with --save-overlays, an
overlay_<name>.png per image showing what the detector saw.
"""

import argparse
import csv
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from yellow_line_detector.line_detector import DetectorConfig, annotate, detect_yellow_line  # noqa: E402

IMG_EXTS = ('.png', '.jpg', '.jpeg', '.bmp', '.tif', '.tiff')


def list_images(root):
    out = []
    for dirpath, _dirs, files in os.walk(root):
        for f in sorted(files):
            if f.lower().endswith(IMG_EXTS):
                out.append(os.path.join(dirpath, f))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--input', required=True, help='folder with images (searched recursively)')
    ap.add_argument('--output', default='', help='where to write report/overlays (default: <input>/eval_out)')
    ap.add_argument('--save-overlays', action='store_true')
    ap.add_argument('--h-min', type=int, default=16)
    ap.add_argument('--h-max', type=int, default=40)
    ap.add_argument('--s-min', type=int, default=70)
    ap.add_argument('--s-max', type=int, default=255)
    ap.add_argument('--v-min', type=int, default=70)
    ap.add_argument('--v-max', type=int, default=255)
    ap.add_argument('--roi-top-ratio', type=float, default=0.45)
    ap.add_argument('--min-area', type=int, default=300)
    ap.add_argument('--process-scale', type=float, default=1.0)
    args = ap.parse_args()

    cfg = DetectorConfig(
        h_min=args.h_min, h_max=args.h_max,
        s_min=args.s_min, s_max=args.s_max,
        v_min=args.v_min, v_max=args.v_max,
        roi_top_ratio=args.roi_top_ratio,
        min_area=args.min_area,
        process_scale=args.process_scale,
    )

    files = list_images(args.input)
    if not files:
        print(f'no images found under {args.input}')
        return 1

    out_dir = args.output or os.path.join(args.input, 'eval_out')
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, 'report.csv')

    n_det = 0
    rows = []
    for path in files:
        img = cv2.imread(path)
        if img is None:
            print(f'skip unreadable {path}')
            continue
        res = detect_yellow_line(img, cfg)
        n_det += int(res.detected)
        cx, cy = res.centroid_px
        rows.append({
            'image': os.path.relpath(path, args.input),
            'detected': int(res.detected),
            'offset_norm': round(res.offset_norm, 4),
            'angle_deg': round(res.angle_deg, 2),
            'x_at_ref_px': round(res.x_at_ref_px, 1),
            'area_px': res.area_px,
            'centroid_x': round(cx, 1),
            'centroid_y': round(cy, 1),
        })
        if args.save_overlays:
            vis = annotate(img, res, cfg)
            name = os.path.splitext(os.path.basename(path))[0]
            cv2.imwrite(os.path.join(out_dir, f'overlay_{name}.png'), vis)

    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    total = len(rows)
    print(f'images      : {total}')
    print(f'detected    : {n_det}  ({100.0 * n_det / total:.1f}%)')
    print(f'not detected: {total - n_det}')
    print(f'report      : {csv_path}')
    if args.save_overlays:
        print(f'overlays    : {out_dir}/overlay_*.png')
    print('params      : '
          f'H[{cfg.h_min},{cfg.h_max}] S[{cfg.s_min},{cfg.s_max}] '
          f'V[{cfg.v_min},{cfg.v_max}] roi_top={cfg.roi_top_ratio} min_area={cfg.min_area}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
