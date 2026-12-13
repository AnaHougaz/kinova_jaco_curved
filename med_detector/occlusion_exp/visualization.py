import _path  # noqa: F401
import argparse
import json
import random
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

import config as cfg
from core.dataset import CocoMedicationDataset
from occlusion_exp.occlusion import VALID_MODES, VALID_SIDES, occlude_bbox

OUT_DIR = cfg.BASE_DIR / "assets" / "vis_occlusion"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def load_samples(split: str, valid_ids: Tuple[int, ...] = (1, 2, 3)) -> List[dict]:
    if split == "train":
        img_dir, ann_file = cfg.TRAIN_IMG_DIR, cfg.TRAIN_ANN_FILE
    elif split == "val":
        img_dir, ann_file = cfg.VAL_IMG_DIR, cfg.VAL_ANN_FILE
    else:
        img_dir, ann_file = cfg.TEST_IMG_DIR, cfg.TEST_ANN_FILE

    with open(ann_file, "r", encoding="utf-8") as f:
        coco = json.load(f)

    anns_by_img: Dict[int, List[dict]] = {img["id"]: [] for img in coco["images"]}
    for ann in coco["annotations"]:
        if int(ann["category_id"]) in valid_ids and int(ann["image_id"]) in anns_by_img:
            anns_by_img[int(ann["image_id"])].append(ann)

    samples = []
    for img_info in coco["images"]:
        img_id = int(img_info["id"])
        boxes, labels = [], []
        for ann in anns_by_img[img_id]:
            x, y, w, h = ann["bbox"]
            if w > 1 and h > 1:
                boxes.append([x, y, x + w, y + h])
                labels.append(int(ann["category_id"]))
        if boxes:
            samples.append(
                {
                    "path": img_dir / img_info["file_name"],
                    "file_name": img_info["file_name"],
                    "boxes": boxes,
                    "labels": labels,
                }
            )
    return samples


def draw_annotations(
    img_rgb: np.ndarray,
    boxes: Sequence[Sequence[float]],
    labels: Sequence[int],
    occ_rects: Sequence[Tuple[int, int, int, int]] = (),
    show_boxes: bool = True,
    show_occ_outline: bool = True,
) -> np.ndarray:
    vis = img_rgb.copy()

    if show_boxes:
        for box, label in zip(boxes, labels):
            x1, y1, x2, y2 = [int(round(v)) for v in box]
            cls_name = cfg.CLASS_NAMES.get(int(label), str(label))
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 220, 90), 2)
            cv2.putText(
                vis,
                cls_name,
                (x1, max(18, y1 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 220, 90),
                2,
            )

    if show_occ_outline:
        for (ox1, oy1, ox2, oy2) in occ_rects:
            cv2.rectangle(vis, (ox1, oy1), (ox2, oy2), (240, 60, 60), 2)

    return vis


def save_levels_grid(
    samples: List[dict],
    ratios: List[float],
    mode: str,
    side: str,
    show_boxes: bool,
    show_occ_outline: bool,
    seed: int,
) -> None:
    """Uma linha por imagem, colunas = porcentagens de oclusão."""
    n_rows = len(samples)
    n_cols = len(ratios)
    fig, axes = plt.subplots(n_rows, n_cols, figsize=(3.6 * n_cols, 3.6 * n_rows))
    axes_2d = np.atleast_2d(axes)

    for r_idx, sample in enumerate(samples):
        img_orig = np.array(Image.open(sample["path"]).convert("RGB"))
        for c_idx, ratio in enumerate(ratios):
            rng = random.Random(seed + r_idx * 100)  # mesma borda ao aumentar % na mesma imagem
            img_occ = img_orig.copy()
            occ_rects = []
            for box in sample["boxes"]:
                img_occ, rect = occlude_bbox(
                    img_occ, box, occ_ratio=ratio, mode=mode, side=side, rng=rng
                )
                if rect is not None:
                    occ_rects.append(rect)

            vis = draw_annotations(
                img_occ,
                sample["boxes"],
                sample["labels"],
                occ_rects=occ_rects,
                show_boxes=show_boxes,
                show_occ_outline=show_occ_outline,
            )
            ax = axes_2d[r_idx, c_idx]
            ax.imshow(vis)
            ax.axis("off")
            if r_idx == 0:
                ax.set_title(f"Oclusão {int(round(ratio * 100))}%", fontsize=11, fontweight="bold")

    fig.suptitle(
        f"Inspeção de Oclusão por Nível — modo='{mode}' | borda='{side}' "
        f"(verde=BBox GT, vermelho=faixa ocluída)",
        fontsize=12,
        fontweight="bold",
    )
    plt.tight_layout()
    out_path = OUT_DIR / f"levels_{mode}_{side}.png"
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"[1/3] Salvo: {out_path}")


def save_modes_comparison(
    sample: dict,
    ratio: float,
    side: str,
    show_boxes: bool,
    seed: int,
) -> None:
    """Compara patch, noise, mean e black na mesma imagem e mesma porcentagem."""
    img_orig = np.array(Image.open(sample["path"]).convert("RGB"))
    fig, axes = plt.subplots(1, len(VALID_MODES) + 1, figsize=(3.8 * (len(VALID_MODES) + 1), 3.8))

    axes[0].imshow(
        draw_annotations(img_orig, sample["boxes"], sample["labels"], show_boxes=show_boxes, show_occ_outline=False)
    )
    axes[0].set_title("Original (0%)", fontweight="bold")
    axes[0].axis("off")

    for idx, mode in enumerate(VALID_MODES, start=1):
        rng = random.Random(seed)
        img_occ = img_orig.copy()
        occ_rects = []
        for box in sample["boxes"]:
            img_occ, rect = occlude_bbox(img_occ, box, occ_ratio=ratio, mode=mode, side=side, rng=rng)
            if rect is not None:
                occ_rects.append(rect)

        vis = draw_annotations(
            img_occ,
            sample["boxes"],
            sample["labels"],
            occ_rects=occ_rects,
            show_boxes=show_boxes,
            show_occ_outline=True,
        )
        axes[idx].imshow(vis)
        axes[idx].set_title(f"modo='{mode}' ({int(round(ratio * 100))}%)", fontweight="bold")
        axes[idx].axis("off")

    fig.suptitle("Comparativo de Preenchimento da Oclusão", fontsize=12, fontweight="bold")
    plt.tight_layout()
    out_path = OUT_DIR / f"modes_compare_{int(round(ratio * 100))}pct.png"
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"[2/3] Salvo: {out_path}")


def save_train_aug_preview(
    n_samples: int,
    occ_prob: float,
    occ_min: float,
    occ_max: float,
) -> None:
    """Mostra exatamente o que o Dataset de treino entrega (Albumentations + oclusão)."""
    valid_ids = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)
    ds = CocoMedicationDataset(
        cfg.TRAIN_IMG_DIR,
        cfg.TRAIN_ANN_FILE,
        valid_category_ids=valid_ids,
        is_train=True,
        use_occlusion_aug=True,
        occ_prob=occ_prob,
        occ_ratio_range=(occ_min, occ_max),
        occ_modes=("patch", "noise"),
    )

    n_show = min(n_samples, len(ds))
    fig, axes = plt.subplots(1, n_show, figsize=(4.0 * n_show, 4.0))
    if n_show == 1:
        axes = [axes]

    for i in range(n_show):
        img_t, target = ds[i]
        img_np = (img_t.permute(1, 2, 0).numpy() * 255.0).clip(0, 255).astype(np.uint8)
        boxes = target["boxes"].numpy().tolist()
        labels = target["labels"].numpy().tolist()

        vis = draw_annotations(img_np, boxes, labels, show_boxes=True, show_occ_outline=False)
        axes[i].imshow(vis)
        axes[i].set_title(f"Train Aug #{i + 1}", fontweight="bold")
        axes[i].axis("off")

    fig.suptitle(
        f"Prévia Real do Treino (Albumentations + Oclusão {int(occ_min*100)}%-{int(occ_max*100)}%, p={occ_prob})",
        fontsize=12,
        fontweight="bold",
    )
    plt.tight_layout()
    out_path = OUT_DIR / "train_aug_preview.png"
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"[3/3] Salvo: {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Visualiza oclusões sintéticas antes do treino.")
    parser.add_argument("--split", default="train", choices=["train", "val", "test"])
    parser.add_argument("--num-images", type=int, default=3, help="Quantidade de imagens na grade.")
    parser.add_argument(
        "--ratios",
        type=float,
        nargs="+",
        default=[0.0, 0.15, 0.30, 0.50, 0.70],
        help="Porcentagens de oclusão (0.0 a 0.9).",
    )
    parser.add_argument("--mode", default="patch", choices=list(VALID_MODES))
    parser.add_argument("--side", default="random", choices=["random", *VALID_SIDES])
    parser.add_argument("--compare-ratio", type=float, default=0.35, help="Porcentagem usada no comparativo de modos.")
    parser.add_argument("--no-boxes", action="store_true", help="Oculta as bboxes GT.")
    parser.add_argument("--no-occ-outline", action="store_true", help="Oculta o contorno vermelho da região ocluída.")
    parser.add_argument("--aug-prob", type=float, default=0.8, help="Probabilidade na prévia de augmentation de treino.")
    parser.add_argument("--aug-min", type=float, default=0.10)
    parser.add_argument("--aug-max", type=float, default=0.35)
    parser.add_argument("--seed", type=int, default=cfg.SEED)
    args = parser.parse_args()

    samples = load_samples(args.split)
    if not samples:
        raise RuntimeError(f"Nenhuma imagem com anotações encontrada no split '{args.split}'.")

    rng = random.Random(args.seed)
    chosen = rng.sample(samples, k=min(args.num_images, len(samples)))

    save_levels_grid(
        samples=chosen,
        ratios=args.ratios,
        mode=args.mode,
        side=args.side,
        show_boxes=not args.no_boxes,
        show_occ_outline=not args.no_occ_outline,
        seed=args.seed,
    )
    save_modes_comparison(
        sample=chosen[0],
        ratio=args.compare_ratio,
        side=args.side,
        show_boxes=not args.no_boxes,
        seed=args.seed,
    )
    save_train_aug_preview(
        n_samples=min(4, args.num_images + 1),
        occ_prob=args.aug_prob,
        occ_min=args.aug_min,
        occ_max=args.aug_max,
    )
    print(f"\nAbra as imagens em: {OUT_DIR}")


if __name__ == "__main__":
    main()
