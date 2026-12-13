import _path  # noqa: F401
import json
import random
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image

import config as cfg
from core.dataset import build_transforms
from occlusion_exp.occlusion import occlude_bbox

SPLITS = ("train", "val", "test")
VALID_CLASSES = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)


def get_bbox_labels_tag(labels: List[int]) -> str:
    """Extrai os nomes únicos das classes presentes nas bboxes da imagem."""
    if not labels:
        return "sem-obj"
    names = sorted({cfg.CLASS_NAMES.get(int(cid), f"cls{cid}") for cid in labels})
    return "-".join(names)


def make_filename(
    orig_img_id: int,
    labels: List[int],
    occ_flag: str,
    alb_flag: str,
    extra_info: str,
    ext: str = ".jpg",
) -> str:
    labels_tag = get_bbox_labels_tag(labels)
    return f"id{orig_img_id:04d}_{labels_tag}_occ-{occ_flag}_alb-{alb_flag}_{extra_info}{ext}"


def append_coco_entry(
    out_images: List[dict],
    out_annotations: List[dict],
    img_np: np.ndarray,
    boxes_xyxy: List[List[float]],
    labels: List[int],
    file_name: str,
    dst_split_dir: Path,
    next_img_id: int,
    next_ann_id: int,
) -> Tuple[int, int]:
    Image.fromarray(img_np).save(dst_split_dir / file_name)
    h, w = img_np.shape[:2]

    out_images.append(
        {
            "id": next_img_id,
            "file_name": file_name,
            "width": int(w),
            "height": int(h),
        }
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


def process_split(src_split_dir: Path, dst_split_dir: Path, apply_aug: bool, seed: int) -> Tuple[int, int]:
    ann_src = src_split_dir / "_annotations.coco.json"
    if not ann_src.exists():
        raise FileNotFoundError(f"Anotação não encontrada: {ann_src}")

    dst_split_dir.mkdir(parents=True, exist_ok=True)
    with open(ann_src, "r", encoding="utf-8") as f:
        coco = json.load(f)

    anns_by_img: Dict[int, List[dict]] = defaultdict(list)
    for ann in coco.get("annotations", []):
        if int(ann["category_id"]) in VALID_CLASSES:
            anns_by_img[int(ann["image_id"])].append(ann)

    alb_transform = build_transforms(is_train=True)
    out_images: List[dict] = []
    out_annotations: List[dict] = []
    next_img_id = 1
    next_ann_id = 1

    occ_pct = int(round(cfg.AUG_OCC_RATIO * 100))
    occ_tag = f"sim-{cfg.AUG_OCC_MODE}{occ_pct}"

    for img_info in coco.get("images", []):
        orig_id = int(img_info["id"])
        src_path = src_split_dir / img_info["file_name"]
        ext = src_path.suffix.lower() if src_path.suffix else ".jpg"

        img_np = np.array(Image.open(src_path).convert("RGB"))
        h, w = img_np.shape[:2]

        boxes: List[List[float]] = []
        labels: List[int] = []
        for ann in anns_by_img.get(orig_id, []):
            x, y, bw, bh = ann["bbox"]
            x1, y1 = max(0.0, float(x)), max(0.0, float(y))
            x2, y2 = min(float(w), float(x + bw)), min(float(h), float(y + bh))
            if (x2 - x1) > 1.0 and (y2 - y1) > 1.0:
                boxes.append([x1, y1, x2, y2])
                labels.append(int(ann["category_id"]))

        # 1. Foto original (sempre entra se AUG_KEEP_ORIGINAL=True ou se split não for aumentado)
        if cfg.AUG_KEEP_ORIGINAL or not apply_aug:
            fname = make_filename(orig_id, labels, occ_flag="nao", alb_flag="nao", extra_info="orig", ext=ext)
            next_img_id, next_ann_id = append_coco_entry(
                out_images, out_annotations, img_np, boxes, labels, fname, dst_split_dir, next_img_id, next_ann_id
            )

        if not apply_aug:
            continue

        # 2. Cópias aumentadas que complementam o dataset
        for copy_idx in range(1, cfg.AUG_COPIES_PER_IMAGE + 1):
            rng = random.Random(seed + orig_id * 100 + copy_idx)

            # 2a. Apenas Albumentations
            if cfg.AUG_ADD_ALB_ONLY:
                tr = alb_transform(image=img_np, bboxes=boxes, class_labels=labels)
                fname = make_filename(
                    orig_id, tr["class_labels"], occ_flag="nao", alb_flag="sim", extra_info=f"v{copy_idx}", ext=ext
                )
                next_img_id, next_ann_id = append_coco_entry(
                    out_images,
                    out_annotations,
                    tr["image"],
                    tr["bboxes"],
                    tr["class_labels"],
                    fname,
                    dst_split_dir,
                    next_img_id,
                    next_ann_id,
                )

            # 2b. Apenas Oclusão
            if cfg.AUG_ADD_OCC_ONLY and boxes:
                img_occ = img_np.copy()
                for box in boxes:
                    img_occ, _ = occlude_bbox(
                        img_occ, box, occ_ratio=cfg.AUG_OCC_RATIO, mode=cfg.AUG_OCC_MODE, side=cfg.AUG_OCC_SIDE, rng=rng
                    )
                fname = make_filename(
                    orig_id, labels, occ_flag=occ_tag, alb_flag="nao", extra_info=f"v{copy_idx}", ext=ext
                )
                next_img_id, next_ann_id = append_coco_entry(
                    out_images, out_annotations, img_occ, boxes, labels, fname, dst_split_dir, next_img_id, next_ann_id
                )

            # 2c. Albumentations + Oclusão
            if cfg.AUG_ADD_ALB_AND_OCC and boxes:
                tr = alb_transform(image=img_np, bboxes=boxes, class_labels=labels)
                img_both = tr["image"].copy()
                for box in tr["bboxes"]:
                    img_both, _ = occlude_bbox(
                        img_both,
                        box,
                        occ_ratio=cfg.AUG_OCC_RATIO,
                        mode=cfg.AUG_OCC_MODE,
                        side=cfg.AUG_OCC_SIDE,
                        rng=rng,
                    )
                fname = make_filename(
                    orig_id, tr["class_labels"], occ_flag=occ_tag, alb_flag="sim", extra_info=f"v{copy_idx}", ext=ext
                )
                next_img_id, next_ann_id = append_coco_entry(
                    out_images,
                    out_annotations,
                    img_both,
                    tr["bboxes"],
                    tr["class_labels"],
                    fname,
                    dst_split_dir,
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
    with open(dst_split_dir / "_annotations.coco.json", "w", encoding="utf-8") as f:
        json.dump(new_coco, f, indent=2, ensure_ascii=False)

    return len(coco.get("images", [])), len(out_images)


def main() -> None:
    out_root = cfg.AUG_DATASETS_ROOT / cfg.AUG_DATASET_NAME
    print(f"Gerando dataset expandido em: {out_root}")
    for s_idx, split in enumerate(SPLITS):
        apply_aug = split in cfg.AUG_APPLY_SPLITS
        n_orig, n_final = process_split(
            src_split_dir=cfg.DATA_ROOT / split,
            dst_split_dir=out_root / split,
            apply_aug=apply_aug,
            seed=cfg.SEED + s_idx * 1000,
        )
        print(f"  [{split:<5}] originais={n_orig:3d} -> total={n_final:4d} (aumentado={apply_aug})")


if __name__ == "__main__":
    main()
