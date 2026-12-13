import _path  # noqa: F401
import argparse
import json
import random
from pathlib import Path
from typing import Dict, List

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch
from PIL import Image
from torchmetrics.detection.mean_ap import MeanAveragePrecision
from torchvision.transforms import functional as F

import config as cfg
from core.model import build_model
from occlusion_exp.occlusion import VALID_MODES, VALID_SIDES, occlude_bbox

ASSETS_DIR = cfg.BASE_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)


def load_coco_split(img_dir: Path, ann_file: Path, valid_ids=(1, 2, 3)):
    with open(ann_file, "r", encoding="utf-8") as f:
        coco = json.load(f)

    anns_by_img: Dict[int, List[dict]] = {img["id"]: [] for img in coco["images"]}
    for ann in coco["annotations"]:
        if int(ann["category_id"]) in valid_ids and int(ann["image_id"]) in anns_by_img:
            anns_by_img[int(ann["image_id"])].append(ann)

    samples = []
    for img_info in coco["images"]:
        img_id = int(img_info["id"])
        img_path = img_dir / img_info["file_name"]
        boxes, labels = [], []
        for ann in anns_by_img[img_id]:
            x, y, w, h = ann["bbox"]
            if w > 1 and h > 1:
                boxes.append([x, y, x + w, y + h])
                labels.append(int(ann["category_id"]))
        samples.append({"path": img_path, "boxes": boxes, "labels": labels})
    return samples


def draw_predictions(img_rgb: np.ndarray, pred: dict, score_thr: float) -> np.ndarray:
    vis = img_rgb.copy()
    boxes = pred["boxes"].cpu().numpy()
    scores = pred["scores"].cpu().numpy()
    labels = pred["labels"].cpu().numpy()

    for box, score, label in zip(boxes, scores, labels):
        if score < score_thr:
            continue
        x1, y1, x2, y2 = map(int, box)
        cls_name = cfg.CLASS_NAMES.get(int(label), str(label))
        cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 220, 100), 2)
        cv2.putText(
            vis,
            f"{cls_name} {score:.2f}",
            (x1, max(18, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 220, 100),
            2,
        )
    return vis


@torch.no_grad()
def evaluate_occlusion_level(
    model: torch.nn.Module,
    samples: List[dict],
    occ_ratio: float,
    mode: str,
    side: str,
    device: torch.device,
    seed: int,
):
    rng = random.Random(seed)
    metric = MeanAveragePrecision(iou_type="bbox", class_metrics=False)
    sample_vis = None

    for idx, item in enumerate(samples):
        img_np = np.array(Image.open(item["path"]).convert("RGB"))
        img_occ = img_np.copy()

        for box in item["boxes"]:
            img_occ, _ = occlude_bbox(
                img_occ, box, occ_ratio=occ_ratio, mode=mode, side=side, rng=rng
            )

        img_t = F.to_tensor(img_occ).to(device)
        pred = model([img_t])[0]

        pred_cpu = {k: v.detach().cpu() for k, v in pred.items()}
        target_cpu = {
            "boxes": torch.tensor(item["boxes"], dtype=torch.float32)
            if item["boxes"]
            else torch.zeros((0, 4), dtype=torch.float32),
            "labels": torch.tensor(item["labels"], dtype=torch.int64)
            if item["labels"]
            else torch.zeros((0,), dtype=torch.int64),
        }
        metric.update([pred_cpu], [target_cpu])

        if idx == 0:
            sample_vis = draw_predictions(img_occ, pred_cpu, cfg.SCORE_THRESHOLD)

    res = metric.compute()
    return {
        "occlusion_pct": int(round(occ_ratio * 100)),
        "map": round(float(res["map"].item()), 4),
        "map_50": round(float(res["map_50"].item()), 4),
        "map_75": round(float(res["map_75"].item()), 4),
    }, sample_vis


def main() -> None:
    parser = argparse.ArgumentParser(description="Teste de estresse de oclusão parcial via BBox.")
    parser.add_argument("--ratios", type=float, nargs="+", default=[0.0, 0.15, 0.30, 0.50, 0.70])
    parser.add_argument("--mode", type=str, default="patch", choices=list(VALID_MODES))
    parser.add_argument("--side", type=str, default="random", choices=["random", *VALID_SIDES])
    parser.add_argument("--split", type=str, default="test", choices=["val", "test"])
    args = parser.parse_args()

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    ckpt_path = cfg.OUTPUT_DIR / "best_model.pth"
    if not ckpt_path.exists():
        raise FileNotFoundError(f"Checkpoint não encontrado: {ckpt_path}. Rode train.py antes.")

    ckpt = torch.load(ckpt_path, map_location=device)
    model = build_model(
        model_name=ckpt.get("model_name", cfg.MODEL_NAME),
        num_classes=cfg.NUM_CLASSES,
        image_size=tuple(ckpt.get("image_size", cfg.IMAGE_SIZE)),
        pretrained=False,
    ).to(device)
    model.load_state_dict(ckpt["model_state_dict"])
    model.eval()

    img_dir = cfg.TEST_IMG_DIR if args.split == "test" else cfg.VAL_IMG_DIR
    ann_file = cfg.TEST_ANN_FILE if args.split == "test" else cfg.VAL_ANN_FILE
    samples = load_coco_split(img_dir, ann_file)

    results = []
    visuals = []

    print(f"Avaliando {len(samples)} imagens ({args.split}) | modo='{args.mode}' | borda='{args.side}'")
    print(f"{'Oclusão':>8} | {'mAP@50:95':>10} | {'mAP@50':>8} | {'mAP@75':>8}")
    print("-" * 44)

    for ratio in args.ratios:
        metrics, vis = evaluate_occlusion_level(
            model, samples, occ_ratio=ratio, mode=args.mode, side=args.side, device=device, seed=cfg.SEED
        )
        results.append(metrics)
        visuals.append((metrics["occlusion_pct"], vis))
        print(
            f"{metrics['occlusion_pct']:>7}% | {metrics['map']:>10.4f} | "
            f"{metrics['map_50']:>8.4f} | {metrics['map_75']:>8.4f}"
        )

    out_json = cfg.OUTPUT_DIR / f"occlusion_benchmark_{args.mode}.json"
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump({"split": args.split, "mode": args.mode, "side": args.side, "results": results}, f, indent=2)

    xs = [r["occlusion_pct"] for r in results]
    fig, ax = plt.subplots(figsize=(7.0, 4.2))
    ax.plot(xs, [r["map"] for r in results], marker="o", linewidth=2, label="mAP@[0.50:0.95]")
    ax.plot(xs, [r["map_50"] for r in results], marker="s", linewidth=2, label="mAP@50")
    ax.plot(xs, [r["map_75"] for r in results], marker="^", linewidth=1.8, linestyle="--", label="mAP@75")
    ax.set_title(f"Curva de Degradação sob Oclusão Parcial (modo: {args.mode})")
    ax.set_xlabel("Área Ocluída da BBox (%)")
    ax.set_ylabel("Score COCO")
    ax.set_ylim(0.0, 1.05)
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.legend()
    plt.tight_layout()
    plt.savefig(ASSETS_DIR / f"occlusion_curve_{args.mode}.png", dpi=250)
    plt.close(fig)

    show_vis = visuals[:5]
    fig2, axes = plt.subplots(1, len(show_vis), figsize=(3.6 * len(show_vis), 3.6))
    if len(show_vis) == 1:
        axes = [axes]
    for ax, (pct, img_v) in zip(axes, show_vis):
        ax.imshow(img_v)
        ax.set_title(f"Oclusão {pct}%")
        ax.axis("off")
    plt.tight_layout()
    plt.savefig(ASSETS_DIR / f"occlusion_samples_{args.mode}.png", dpi=200)
    plt.close(fig2)

    print(f"\nSalvo em: {out_json} e {ASSETS_DIR}")


if __name__ == "__main__":
    main()
