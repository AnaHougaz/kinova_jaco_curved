import _path  # noqa: F401
import json
import random
from collections import defaultdict
from pathlib import Path
from typing import Dict, List

import numpy as np
from PIL import Image

import config as cfg
from occlusion_exp.occlusion import occlude_bbox

SPLITS = ("train", "val", "test")
VALID_CLASSES = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)


def generate_split(src_dir: Path, dst_dir: Path, mode: str, ratio: float, seed: int) -> int:
    ann_src = src_dir / "_annotations.coco.json"
    if not ann_src.exists():
        raise FileNotFoundError(f"Anotação não encontrada: {ann_src}")

    dst_dir.mkdir(parents=True, exist_ok=True)
    with open(ann_src, "r", encoding="utf-8") as f:
        coco = json.load(f)

    anns_by_img: Dict[int, List[dict]] = defaultdict(list)
    for ann in coco.get("annotations", []):
        if int(ann["category_id"]) in VALID_CLASSES:
            anns_by_img[int(ann["image_id"])].append(ann)

    rng = random.Random(seed)
    count = 0

    for img_info in coco.get("images", []):
        img_id = int(img_info["id"])
        file_name = img_info["file_name"]
        img_np = np.array(Image.open(src_dir / file_name).convert("RGB"))
        h, w = img_np.shape[:2]

        if ratio > 0.0:
            for ann in anns_by_img.get(img_id, []):
                x, y, bw, bh = ann["bbox"]
                x1, y1 = max(0.0, float(x)), max(0.0, float(y))
                x2, y2 = min(float(w), float(x + bw)), min(float(h), float(y + bh))
                if (x2 - x1) > 1.0 and (y2 - y1) > 1.0:
                    img_np, _ = occlude_bbox(
                        img_np,
                        [x1, y1, x2, y2],
                        occ_ratio=ratio,
                        mode=mode,
                        side=cfg.OCC_SIDE,
                        rng=rng,
                    )

        Image.fromarray(img_np).save(dst_dir / file_name)
        count += 1

    with open(dst_dir / "_annotations.coco.json", "w", encoding="utf-8") as f:
        json.dump(coco, f, indent=2, ensure_ascii=False)

    return count


def main() -> None:
    if not cfg.BASE_ALB_DIR.exists():
        raise FileNotFoundError(
            f"{cfg.BASE_ALB_DIR} não existe. Rode primeiro: python3 core/build_base_alb_dataset.py"
        )

    for m_idx, mode in enumerate(cfg.OCC_MODES):
        for r_idx, ratio in enumerate(cfg.OCC_RATIOS):
            pct_folder = f"{int(round(ratio * 100))}pct"
            out_base = cfg.OCC_OUT_ROOT / mode / pct_folder
            counts = {}
            for s_idx, split in enumerate(SPLITS):
                seed = cfg.SEED + m_idx * 10000 + r_idx * 100 + s_idx
                counts[split] = generate_split(
                    src_dir=cfg.BASE_ALB_DIR / split,
                    dst_dir=out_base / split,
                    mode=mode,
                    ratio=ratio,
                    seed=seed,
                )
            print(
                f"[{mode:<5} | {pct_folder:<5}] -> {out_base} "
                f"(train={counts['train']}, val={counts['val']}, test={counts['test']})"
            )


if __name__ == "__main__":
    main()
