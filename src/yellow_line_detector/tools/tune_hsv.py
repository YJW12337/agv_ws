#!/usr/bin/env python3
"""Grid-search HSV thresholds against labelled folders of images.

Folder layout:
  positives/   images that DO contain the yellow line
  negatives/   images that do NOT contain it (other yellow objects, floor, blur)

Usage:
  python3 tools/tune_hsv.py --positive /data/pos --negative /data/neg
  python3 tools/tune_hsv.py --positive /data/pos --negative /data/neg --full

Prints the top candidates (detection rate on positives = recall, detection
rate on negatives = false-positive rate) and writes best_params.yaml plus
ready-to-paste `ros2 param set` commands.

Scoring: score = recall - false_positive_rate. Detection uses the same
pipeline as the node: ROI -> HSV threshold -> 5x5 open/close -> largest
blob -> area >= min_area.
"""

import argparse
import itertools
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

IMG_EXTS = ('.png', '.jpg', '.jpeg', '.bmp', '.tif', '.tiff')

GRID_QUICK = {
    'h_min': [8, 12, 16, 20],
    'h_max': [30, 34, 38, 42],
    's_min': [40, 70, 100],
    'v_min': [30, 60, 90],
}
GRID_FULL = {
    'h_min': [4, 8, 12, 16, 20, 24],
    'h_max': [28, 32, 36, 40, 44, 48],
    's_min': [30, 50, 70, 90, 110],
    'v_min': [20, 40, 60, 80, 100],
}


def list_images(root):
    out = []
    for dirpath, _dirs, files in os.walk(root):
        for f in sorted(files):
            if f.lower().endswith(IMG_EXTS):
                out.append(os.path.join(dirpath, f))
    return out


def load_hsv_rois(folder, roi_top_ratio, blur_ksize):
    """Pre-compute the HSV ROI of every image once (the expensive part)."""
    rois = []
    for path in list_images(folder):
        img = cv2.imread(path)
        if img is None:
            continue
        h = img.shape[0]
        y0 = int(max(0, min(h - 1, round(roi_top_ratio * h))))
        roi = img[y0:h, :]
        if blur_ksize and blur_ksize > 1:
            k = int(blur_ksize) | 1
            roi = cv2.GaussianBlur(roi, (k, k), 0)
        rois.append(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV))
    return rois


def blob_area(hsv_roi, low, high, kernel):
    mask = cv2.inRange(hsv_roi, low, high)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return 0.0
    return max(cv2.contourArea(c) for c in contours)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--positive', required=True, help='folder: images WITH the yellow line')
    ap.add_argument('--negative', required=True, help='folder: images WITHOUT the line')
    ap.add_argument('--roi-top-ratio', type=float, default=0.45)
    ap.add_argument('--min-area', type=int, default=300)
    ap.add_argument('--morph-ksize', type=int, default=5)
    ap.add_argument('--blur-ksize', type=int, default=5)
    ap.add_argument('--full', action='store_true', help='use the denser grid (slower)')
    ap.add_argument('--output', default='', help='best_params.yaml path')
    args = ap.parse_args()

    pos = load_hsv_rois(args.positive, args.roi_top_ratio, args.blur_ksize)
    neg = load_hsv_rois(args.negative, args.roi_top_ratio, args.blur_ksize)
    if not pos or not neg:
        print(f'need images in both folders (positive={len(pos)}, negative={len(neg)})')
        return 1

    k = int(args.morph_ksize) | 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    grid = GRID_FULL if args.full else GRID_QUICK

    combos = list(itertools.product(
        grid['h_min'], grid['h_max'], grid['s_min'], grid['v_min']))
    combos = [c for c in combos if c[0] < c[1]]
    print(f'images: {len(pos)} positive, {len(neg)} negative; {len(combos)} threshold combos')

    results = []
    for h_min, h_max, s_min, v_min in combos:
        low = np.array([h_min, s_min, v_min], dtype=np.uint8)
        high = np.array([h_max, 255, 255], dtype=np.uint8)
        pos_areas = [blob_area(r, low, high, kernel) for r in pos]
        neg_areas = [blob_area(r, low, high, kernel) for r in neg]
        tp = sum(a >= args.min_area for a in pos_areas)
        fp = sum(a >= args.min_area for a in neg_areas)
        recall = tp / len(pos)
        fpr = fp / len(neg)
        # Margin: how far the closest positive is above min_area, times how
        # far the closest negative is below it. Used only to break ties, so
        # that among equally-scoring thresholds we pick the one with the most
        # headroom on both sides instead of the loosest one.
        pos_margin = min(10.0, min(pos_areas) / args.min_area)
        neg_margin = min(10.0, min(args.min_area / max(a, 1.0) for a in neg_areas))
        results.append({
            'h_min': h_min, 'h_max': h_max, 's_min': s_min, 'v_min': v_min,
            'tp': tp, 'fp': fp, 'recall': recall, 'fpr': fpr,
            'score': recall - fpr, 'margin': pos_margin * neg_margin,
        })

    results.sort(key=lambda r: (r['score'], r['margin'], r['recall'], -r['fpr']), reverse=True)
    print('\n top candidates (score = recall - fpr; margin breaks ties):')
    print('  H-range   S>=  V>=   recall   fpr    score   margin')
    for r in results[:8]:
        print(f"  {r['h_min']:2d}-{r['h_max']:2d}    {r['s_min']:3d}  {r['v_min']:3d}   "
              f"{r['recall']:5.2f}  {r['fpr']:5.2f}  {r['score']:6.2f}  {r['margin']:7.2f}")

    best = results[0]
    if best['recall'] < 1.0 or best['fpr'] > 0.0:
        print('\n  NOTE: no combo is perfect; inspect overlays with batch_eval.py and')
        print('        consider recording more/varied samples or adjusting ROI/min_area.')

    out = args.output or os.path.join(os.path.dirname(args.positive.rstrip('/')) or '.',
                                      'best_params.yaml')
    with open(out, 'w') as f:
        f.write('# best HSV thresholds found by tools/tune_hsv.py\n')
        for key in ('h_min', 'h_max', 's_min', 'v_min'):
            f.write(f'{key}: {best[key]}\n')
        f.write(f"roi_top_ratio: {args.roi_top_ratio}\n")
        f.write(f"min_area: {args.min_area}\n")
    print(f'\nwrote {out}')
    print('\napply live:')
    for key in ('h_min', 'h_max', 's_min', 'v_min'):
        print(f'  ros2 param set /yellow_line_detector {key} {best[key]}')
    if best['recall'] < 1.0:
        print('  # recall < 1.0: some positives are still missed')
    if best['fpr'] > 0.0:
        print('  # fpr > 0: some negatives still trigger a detection')
    return 0


if __name__ == '__main__':
    sys.exit(main())
