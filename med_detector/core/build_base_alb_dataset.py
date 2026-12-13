import _path  # noqa: F401
import json
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image

import config as cfg
from core.dataset import build_transforms

SPLITS = ("train", "val", "test")
VALID_CLASSES = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)


def labels_to_tag(labels: List[int]) -> str:
    if not labels:
        return "sem-obj"
    names = sorted({cfg.CLASS_NAMES.get(int(cid), f"cls{cid}") for cid in labels})
    return "-".join(names)


def save_entry(
    out_images: List[dict],
    out_annotations: List[dict],
    img_np: np.ndarray,
    boxes_xyxy: List[List[float]],
    labels: List[int],
    file_name: str,
    dst_dir: Path,
    next_img_id: int,
    next_ann_id: int,
) -> Tuple[int, int]:
    Image.fromarray(img_np).save(dst_dir / file_name)
    h, w = img_np.shape[:2]

    out_images.append(
        {"id": next_img_id, "file_name": file_name, "width": int(w), "height": int(h)}
    )
    for box, cid in zip(boxes_xyxy, labels):
        x1, y1, x2, y2 = [float(v) for v in box]
        bw, bh = max(0.0, x2 - x1), max(0.0, y2 - y1)
        if bw <= 1.0 or bh <= 1.0:
            continue
        out_annotations.append(
            {
                "id": next_ann_id,
                "image_id": next_img_id,
                "category_id": int(cid),
                "bbox": [round(x1, 2), round(y1, 2), round(bw, 2), round(bh, 2)],
                "area": round(bw * bh, 2),
                "iscrowd": 0,
            }
        )
        next_ann_id += 1

    return next_img_id + 1, next_ann_id


def build_split(src_dir: Path, dst_dir: Path, apply_alb: bool) -> Tuple[int, int]:
    ann_src = src_dir / "_annotations.coco.json"
    if not ann_src.exists():
        raise FileNotFoundError(f"Não encontrado: {ann_src}")

    dst_dir.mkdir(parents=True, exist_ok=True)
    with open(ann_src, "r", encoding="utf-8") as f:
        coco = json.load(f)

    anns_by_img: Dict[int, List[dict]] = defaultdict(list)
    for ann in coco.get("annotations", []):
        if int(ann["category_id"]) in VALID_CLASSES:
            anns_by_img[int(ann["image_id"])].append(ann)

    alb = build_transforms(is_train=True)
    out_images: List[dict] = []
    out_annotations: List[dict] = []
    next_img_id, next_ann_id = 1, 1

    for img_info in coco.get("images", []):
        orig_id = int(img_info["id"])
        src_path = src_dir / img_info["file_name"]
        ext = src_path.suffix.lower() if src_path.suffix else ".jpg"

        img_np = np.array(Image.open(src_path).convert("RGB"))
        h, w = img_np.shape[:2]

        boxes, labels = [], []
        for ann in anns_by_img.get(orig_id, []):
            x, y, bw, bh = ann["bbox"]
            x1, y1 = max(0.0, float(x)), max(0.0, float(y))
            x2, y2 = min(float(w), float(x + bw)), min(float(h), float(y + bh))
            if (x2 - x1) > 1.0 and (y2 - y1) > 1.0:
                boxes.append([x1, y1, x2, y2])
                labels.append(int(ann["category_id"]))

        # 1. Original renomeada: id0012_blister-caixa_orig.jpg
        tag = labels_to_tag(labels)
        orig_name = f"id{orig_id:04d}_{tag}_orig{ext}"
        next_img_id, next_ann_id = save_entry(
            out_images, out_annotations, img_np, boxes, labels, orig_name, dst_dir, next_img_id, next_ann_id
        )

        # 2. Cópias Albumentations: id0012_blister-caixa_alb1.jpg ...
        if apply_alb and boxes:
            for k in range(1, cfg.ALB_COPIES_PER_IMAGE + 1):
                tr = alb(image=img_np, bboxes=boxes, class_labels=labels)
                alb_tag = labels_to_tag(tr["class_labels"])
                alb_name = f"id{orig_id:04d}_{alb_tag}_alb{k}{ext}"
                next_img_id, next_ann_id = save_entry(
                    out_images,
                    out_annotations,
                    tr["image"],
                    tr["bboxes"],
                    tr["class_labels"],
                    alb_name,
                    dst_dir,
                    next_img_id,
                    next_ann_id,
                )

    new_coco = {
        "info": coco.get("info", {}),
        "licenses": coco.get("licenses", []),
        "categories": coco.get("categories", []),
        "images": out_images,
        "annotations": out_annotations,
    }
    with open(dst_dir / "_annotations.coco.json", "w", encoding="utf-8") as f:
        json.dump(new_coco, f, indent=2, ensure_ascii=False)

    return len(coco.get("images", [])), len(out_images)


def main() -> None:
    print(f"Construindo dataset base (Originais + Albumentations) em: {cfg.BASE_ALB_DIR}")
    for split in SPLITS:
        apply_alb = split in cfg.ALB_APPLY_SPLITS
        n_orig, n_total = build_split(
            src_dir=cfg.DATA_ROOT / split,
            dst_dir=cfg.BASE_ALB_DIR / split,
            apply_alb=apply_alb,
        )
        print(f"  [{split:<5}] originais={n_orig:3d} -> total={n_total:4d} (alb={apply_alb})")


if __name__ == "__main__":
    main()
