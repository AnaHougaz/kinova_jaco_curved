import _path  # noqa: F401
import argparse
import json
import random
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Sequence

import numpy as np
from PIL import Image

import config as cfg
from occlusion_exp.occlusion import occlude_bbox

SPLITS = ("train", "val", "test")
VALID_CLASSES = (1, 2, 3)


def build_split(
    src_split_dir: Path,
    dst_split_dir: Path,
    occ_ratio: float,
    modes: Sequence[str],
    side: str,
    seed: int,
) -> int:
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

    for img_info in coco.get("images", []):
        img_id = int(img_info["id"])
        file_name = img_info["file_name"]
        src_img_path = src_split_dir / file_name
        dst_img_path = dst_split_dir / file_name

        img_np = np.array(Image.open(src_img_path).convert("RGB"))
        rng = random.Random(seed + img_id * 31)

        if occ_ratio > 0.0:
            for ann in anns_by_img.get(img_id, []):
                x, y, w, h = ann["bbox"]
                if w <= 1 or h <= 1:
                    continue
                chosen_mode = rng.choice(list(modes))
                img_np, _ = occlude_bbox(
                    img_np,
                    (x, y, x + w, y + h),
                    occ_ratio=occ_ratio,
                    mode=chosen_mode,
                    side=side,
                    rng=rng,
                )

        Image.fromarray(img_np).save(dst_img_path)

    with open(dst_split_dir / "_annotations.coco.json", "w", encoding="utf-8") as f:
        json.dump(coco, f, indent=2, ensure_ascii=False)

    return len(coco.get("images", []))


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Constrói datasets COCO separados por tipo e nível de oclusão (train/val/test)."
    )
    parser.add_argument(
        "--modes",
        nargs="+",
        default=list(cfg.OCCLUSION_MODES),
        help="Tipos de oclusão individuais a gerar (padrão: patch noise mean black).",
    )
    parser.add_argument(
        "--ratios",
        type=float,
        nargs="+",
        default=list(cfg.OCCLUSION_RATIOS),
        help="Porcentagens de oclusão de 0.0 a 0.9 (padrão vem de config.py).",
    )
    parser.add_argument(
        "--mixed",
        action="store_true",
        help="Gera dataset misturado usando cfg.MIXED_OCCLUSION_MODES em vez dos 4 separados.",
    )
    args = parser.parse_args()

    out_root = cfg.OCCLUSION_DATASETS_ROOT
    out_root.mkdir(parents=True, exist_ok=True)

    targets = [("mixed", tuple(cfg.MIXED_OCCLUSION_MODES))] if args.mixed else [(m, (m,)) for m in args.modes]

    for folder_name, active_modes in targets:
        for ratio in args.ratios:
            pct = int(round(ratio * 100))
            ds_dir = out_root / folder_name / f"occ_{pct:02d}"
            counts = {}
            for s_idx, split in enumerate(SPLITS):
                n = build_split(
                    src_split_dir=cfg.DATA_ROOT / split,
                    dst_split_dir=ds_dir / split,
                    occ_ratio=ratio,
                    modes=active_modes,
                    side=cfg.OCCLUSION_SIDE,
                    seed=cfg.SEED + s_idx * 1000,
                )
                counts[split] = n
            print(
                f"[OK] {folder_name:<6} | occ={pct:02d}% -> {ds_dir} "
                f"(train={counts['train']}, val={counts['val']}, test={counts['test']})"
            )


if __name__ == "__main__":
    main()
