#!/usr/bin/env python3
"""把录制路径画出来, 一眼看清 90° 转弯、定位修正偏移、静止毛球。

用法:
    python3 plot_recorded_path.py <路径.yaml> [更多.yaml ...]
      --time       按时间戳着色 (蓝→红), 看哪段停了/毛球/跳变
      --arrows     画每个点的朝向箭头
      --idx        标注点序号 (点数<=60 时默认开)
      --out F.png  输出图片 (默认 <第一个输入>_plot.png)

对比原始/清理后:
    python3 plot_recorded_path.py recorded_path_xxx.yaml recorded_path_xxx_cleaned.yaml

依赖: matplotlib (系统 python 缺的话: pip3 install matplotlib)
"""

import argparse
import math
import os
import re

import matplotlib
matplotlib.use("Agg")  # 无显示环境也能出图
import matplotlib.pyplot as plt


def parse_path(path):
    points = []
    with open(path, "r") as f:
        for line in f:
            m = re.match(
                r"\s*-\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*"
                r"([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\]", line)
            if m:
                points.append([float(m.group(1)), float(m.group(2)),
                               float(m.group(3)), float(m.group(4))])
    return points


def main():
    ap = argparse.ArgumentParser(description="画录制路径")
    ap.add_argument("inputs", nargs="+", help="一个或多个路径 YAML")
    ap.add_argument("--time", action="store_true", help="按时间戳着色")
    ap.add_argument("--arrows", action="store_true", help="画朝向箭头")
    ap.add_argument("--idx", action="store_true", help="标注点序号")
    ap.add_argument("--out", default="", help="输出图片路径")
    args = ap.parse_args()

    fig, ax = plt.subplots(figsize=(12, 9))
    colors = ["tab:blue", "tab:orange", "tab:green", "tab:red",
              "tab:purple", "tab:brown"]

    for i, path in enumerate(args.inputs):
        pts = parse_path(path)
        if len(pts) < 2:
            print(f"⚠ {path}: 点数不足 ({len(pts)})")
            continue
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        label = os.path.basename(path).replace("recorded_path_", "").replace(".yaml", "")

        if args.time and len(args.inputs) == 1:
            t = [p[3] for p in pts]
            sc = ax.scatter(xs, ys, c=t, cmap="viridis", s=30, zorder=3,
                            label=f"{label} (时间着色)")
            fig.colorbar(sc, ax=ax, label="timestamp (s)")
        else:
            c = colors[i % len(colors)]
            ax.plot(xs, ys, "-", color=c, lw=2, label=label, zorder=2)
            ax.scatter(xs, ys, color=c, s=18, zorder=3)

        # 起点 / 终点
        ax.scatter([xs[0]], [ys[0]], marker="o", s=160, facecolor="none",
                   edgecolor="green", lw=2.5, zorder=5, label="起点" if i == 0 else None)
        ax.scatter([xs[-1]], [ys[-1]], marker="X", s=160, color="red",
                   zorder=5, label="终点" if i == 0 else None)

        # 朝向箭头
        if args.arrows:
            step = max(1, len(pts) // 40)
            for j in range(0, len(pts), step):
                L = 0.4
                ax.annotate("", xy=(xs[j] + L * math.cos(pts[j][2]),
                                    ys[j] + L * math.sin(pts[j][2])),
                            xytext=(xs[j], ys[j]),
                            arrowprops=dict(arrowstyle="->", color=c, lw=1.2,
                                            alpha=0.6))

        # 序号
        show_idx = args.idx or (len(pts) <= 60 and len(args.inputs) == 1)
        if show_idx:
            for j, (x, y) in enumerate(zip(xs, ys)):
                ax.annotate(str(j), (x, y), textcoords="offset points",
                            xytext=(4, 4), fontsize=7, color=c, alpha=0.8)

    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("录制路径")
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()

    out = args.out or os.path.splitext(args.inputs[0])[0] + "_plot.png"
    fig.savefig(out, dpi=130)
    print(f"✅ 已保存: {out}")


if __name__ == "__main__":
    main()
