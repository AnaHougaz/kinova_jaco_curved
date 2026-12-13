import _path  # noqa: F401
import argparse
import json
import random
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Sequence

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

import config as cfg
from core.dataset import build_transforms

OUT_DIR = cfg.BASE_DIR / "assets" / "vis_albumentations"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def draw_boxes(img_rgb: np.ndarray, boxes: Sequence[Sequence[float]], labels: Sequence[int]) -> np.ndarray:
    vis = img_rgb.copy()
    for box, cid in zip(boxes, labels):
        x1, y1, x2, y2 = [int(round(v)) for v in box]
        cls_name = cfg.CLASS_NAMES.get(int(cid), str(cid))
        cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 220, 90), 2)
        cv2.putText(
            vis,
            cls_name,
            (x1, max(18, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            (0, 220, 90),
            2,
        )
    return vis


def save_alb_variations(n_images: int, n_vars: int, seed: int) -> None:
    """Compara a mesma imagem original com N aplicações aleatórias do Albumentations."""
    valid_ids = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)
    with open(cfg.TRAIN_ANN_FILE, "r", encoding="utf-8") as f:
        coco = json.load(f)

    anns_by_img: Dict[int, List[dict]] = defaultdict(list)
    for ann in coco.get("annotations", []):
        if int(ann["category_id"]) in valid_ids:
            anns_by_img[int(ann["image_id"])].append(ann)

    samples = []
    for img_info in coco.get("images", []):
        iid = int(img_info["id"])
        boxes, labels = [], []
        for ann in anns_by_img.get(iid, []):
            x, y, w, h = ann["bbox"]
            if w > 1 and h > 1:
                boxes.append([x, y, x + w, y + h])
                labels.append(int(ann["category_id"]))
        if boxes:
            samples.append({"path": cfg.TRAIN_IMG_DIR / img_info["file_name"], "boxes": boxes, "labels": labels})

    rng = random.Random(seed)
    chosen = rng.sample(samples, k=min(n_images, len(samples)))
    alb = build_transforms(is_train=True)

    n_rows = len(chosen)
    n_cols = n_vars + 1
    fig, axes = plt.subplots(n_rows, n_cols, figsize=(3.6 * n_cols, 3.6 * n_rows))
    axes_2d = np.array(axes).reshape(n_rows, n_cols)

    for r, item in enumerate(chosen):
        img_orig = np.array(Image.open(item["path"]).convert("RGB"))
        axes_2d[r, 0].imshow(draw_boxes(img_orig, item["boxes"], item["labels"]))
        axes_2d[r, 0].axis("off")
        if r == 0:
            axes_2d[r, 0].set_title("Original", fontweight="bold")

        for c in range(1, n_cols):
            tr = alb(image=img_orig, bboxes=item["boxes"], class_labels=item["labels"])
            vis = draw_boxes(tr["image"], tr["bboxes"], tr["class_labels"])
            axes_2d[r, c].imshow(vis)
            axes_2d[r, c].axis("off")
            if r == 0:
                axes_2d[r, c].set_title(f"Albumentations #{c}", fontweight="bold")

    fig.suptitle("Inspeção de Albumentations + Recálculo de BBoxes", fontsize=13, fontweight="bold")
    plt.tight_layout()
    out_path = OUT_DIR / "alb_variations_grid.png"
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"[1/2] Salvo: {out_path}")


def save_offline_dataset_preview(n_images: int, seed: int) -> None:
    """Se o dataset expandido já foi gerado, mostra as variantes (orig, alb, occ, alb+occ) lado a lado."""
    aug_root = getattr(cfg, "AUG_DATASETS_ROOT", cfg.BASE_DIR / "data" / "augmented_datasets")
    aug_name = getattr(cfg, "AUG_DATASET_NAME", "med_expanded_patch30_alb")
    split_dir = Path(aug_root) / aug_name / "train"
    ann_file = split_dir / "_annotations.coco.json"

    if not ann_file.exists():
        print(f"[2/2] Dataset expandido ainda não encontrado em {split_dir} (pulei esta prévia).")
        return

    with open(ann_file, "r", encoding="utf-8") as f:
        coco = json.load(f)

    anns_by_img: Dict[int, List[dict]] = defaultdict(list)
    for ann in coco.get("annotations", []):
        anns_by_img[int(ann["image_id"])].append(ann)

    groups: Dict[str, List[dict]] = defaultdict(list)
    for img_info in coco.get("images", []):
        prefix = img_info["file_name"].split("_")[0]  # ex.: id0012
        groups[prefix].append(img_info)

    rng = random.Random(seed)
    keys = rng.sample(list(groups.keys()), k=min(n_images, len(groups)))
    n_rows = len(keys)
    n_cols = max(len(groups[k]) for k in keys)

    fig, axes = plt.subplots(n_rows, n_cols, figsize=(3.8 * n_cols, 3.8 * n_rows))
    axes_2d = np.array(axes).reshape(n_rows, n_cols)

    for r, key in enumerate(keys):
        items = sorted(groups[key], key=lambda x: x["file_name"])
        for c in range(n_cols):
            ax = axes_2d[r, c]
            ax.axis("off")
            if c >= len(items):
                continue
            info = items[c]
            img_np = np.array(Image.open(split_dir / info["file_name"]).convert("RGB"))
            boxes, labels = [], []
            for ann in anns_by_img.get(int(info["id"]), []):
                x, y, w, h = ann["bbox"]
                boxes.append([x, y, x + w, y + h])
                labels.append(int(ann["category_id"]))

            ax.imshow(draw_boxes(img_np, boxes, labels))
            short_title = info["file_name"].replace(f"{key}_", "")
            ax.set_title(short_title, fontsize=8.5, fontweight="bold")

    fig.suptitle(f"Dataset Expandido Gerado ({aug_name}/train)", fontsize=12, fontweight="bold")
    plt.tight_layout()
    out_path = OUT_DIR / "offline_dataset_preview.png"
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"[2/2] Salvo: {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Visualiza transformações Albumentations e dataset expandido.")
    parser.add_argument("--num-images", type=int, default=3, help="Quantidade de imagens na grade.")
    parser.add_argument("--num-vars", type=int, default=4, help="Variações Albumentations por imagem.")
    parser.add_argument("--seed", type=int, default=cfg.SEED)
    args = parser.parse_args()

    save_alb_variations(n_images=args.num_images, n_vars=args.num_vars, seed=args.seed)
    save_offline_dataset_preview(n_images=args.num_images, seed=args.seed)


if __name__ == "__main__":
    main()
