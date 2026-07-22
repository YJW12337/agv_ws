#!/usr/bin/env python3
"""调用官方 BEVPlace2/BEVPlace++ REIN.py 为 BEV 图片提取全局 descriptor。"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import List

import cv2
import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="用官方 BEVPlace++ 代码和 model_best.pth.tar 提取 BEV 全局 descriptor。"
    )
    parser.add_argument("--bev-dir", type=Path, required=True, help="包含 bev_imgs/ 和 manifest.csv 的某个 BEV variant 目录。")
    parser.add_argument("--checkpoint", type=Path, default=Path("CNN_weight/model_best.pth.tar"))
    parser.add_argument(
        "--bevplace-code-dir",
        type=Path,
        default=None,
        help="官方 BEVPlace2 代码目录，目录下应包含 REIN.py；默认使用本脚本所在目录。",
    )
    parser.add_argument("--output", type=Path, default=None, help="输出 .npz；默认写到 <bev-dir>/descriptors_bevplace.npz。")
    parser.add_argument("--batch-size", type=int, default=16)
    parser.add_argument("--save-local-feats", action="store_true", help="同时保存 local_feats，体积会明显变大。")
    parser.add_argument(
        "--allow-resnet-download",
        action="store_true",
        help="允许官方 REIN.py 构造 ResNet 时下载 torchvision 预训练权重；默认禁用下载，随后由 checkpoint 覆盖参数。",
    )
    return parser.parse_args()


def read_manifest(bev_dir: Path) -> List[dict]:
    manifest_path = bev_dir / "manifest.csv"
    with manifest_path.open("r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def load_image(bev_dir: Path, row: dict) -> np.ndarray:
    image_path = bev_dir / "bev_imgs" / row["image_name"]
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f"failed to read BEV image: {image_path}")
    # 官方 dataloader 读取灰度图后 /256，并复制为 3 通道。
    image = (image.astype(np.float32) / 256.0)[None, :, :]
    return np.repeat(image, 3, axis=0)


def import_bevplace_model(code_dir: Path, allow_resnet_download: bool):
    sys.path.insert(0, str(code_dir.resolve()))
    if not allow_resnet_download:
        # 官方 REIN.py 旧写法会尝试下载 torchvision 的预训练 ResNet。
        # 离线验证时 checkpoint 会覆盖权重，所以这里禁掉下载更稳。
        import torchvision.models as tv_models

        original_resnet34 = tv_models.resnet34

        def resnet34_no_download(*args, **kwargs):
            kwargs["pretrained"] = False
            kwargs.pop("weights", None)
            return original_resnet34(*args, **kwargs)

        tv_models.resnet34 = resnet34_no_download

    from REIN import REIN  # noqa: WPS433

    return REIN


def load_trusted_checkpoint(torch, checkpoint_path: Path, map_location: str):
    """兼容 PyTorch 2.6+ 的 weights_only 默认值变化，加载本地可信 checkpoint。"""
    try:
        return torch.load(str(checkpoint_path), map_location=map_location)
    except TypeError:
        return torch.load(str(checkpoint_path), map_location=map_location)
    except Exception as exc:
        if "Weights only load failed" not in str(exc):
            raise
        return torch.load(str(checkpoint_path), map_location=map_location, weights_only=False)


def main() -> None:
    args = parse_args()
    if args.batch_size <= 0:
        raise ValueError("--batch-size must be positive")

    try:
        import torch
    except ImportError as exc:
        raise SystemExit(
            "当前 Python 环境没有 PyTorch，无法加载 CNN_weight/model_best.pth.tar。"
            "请先安装与本机 CUDA 匹配的 torch/torchvision，或在 BEVPlace++ conda 环境中运行本脚本。"
        ) from exc

    if not torch.cuda.is_available():
        raise SystemExit(
            "官方 BEVPlace2 的 REIN.py 在 forward 中硬编码了 .cuda()，当前环境没有可用 CUDA，"
            "请在 GPU/PyTorch CUDA 环境中运行。"
        )

    bev_dir = args.bev_dir.resolve()
    output_path = args.output.resolve() if args.output else bev_dir / "descriptors_bevplace.npz"
    rows = read_manifest(bev_dir)
    if not rows:
        raise RuntimeError(f"empty manifest: {bev_dir / 'manifest.csv'}")

    code_dir = args.bevplace_code_dir.resolve() if args.bevplace_code_dir else Path(__file__).resolve().parent
    REIN = import_bevplace_model(code_dir, args.allow_resnet_download)
    model = REIN().cuda().eval()
    checkpoint = load_trusted_checkpoint(torch, args.checkpoint, map_location="cuda")
    state_dict = checkpoint["state_dict"] if isinstance(checkpoint, dict) and "state_dict" in checkpoint else checkpoint
    model.load_state_dict(state_dict)

    global_descs = []
    local_feats = []
    ids = []
    with torch.no_grad():
        for begin in range(0, len(rows), args.batch_size):
            batch_rows = rows[begin : begin + args.batch_size]
            batch = np.stack([load_image(bev_dir, row) for row in batch_rows], axis=0)
            tensor = torch.from_numpy(batch).cuda(non_blocking=True)
            _, local_feat, global_desc = model(tensor)
            global_descs.append(global_desc.detach().cpu().numpy().astype(np.float32))
            if args.save_local_feats:
                local_feats.append(local_feat.detach().cpu().numpy().astype(np.float32))
            ids.extend(int(row["id"]) for row in batch_rows)

    arrays = {
        "ids": np.array(ids, dtype=np.int32),
        "descriptors": np.concatenate(global_descs, axis=0),
    }
    if args.save_local_feats:
        arrays["local_feats"] = np.concatenate(local_feats, axis=0)
    np.savez_compressed(output_path, **arrays)

    summary = {
        "bev_dir": str(bev_dir),
        "checkpoint": str(args.checkpoint.resolve()),
        "bevplace_code_dir": str(code_dir),
        "output": str(output_path),
        "num_images": len(rows),
        "descriptor_dim": int(arrays["descriptors"].shape[1]),
        "saved_local_feats": bool(args.save_local_feats),
    }
    with output_path.with_suffix(".summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
