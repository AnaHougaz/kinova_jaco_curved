import json
import random
import shutil
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any, Dict, List, Tuple

import config as cfg

SPLITS = ("train", "val", "test")
RATIOS = {"train": 0.70, "val": 0.15, "test": 0.15}
VALID_CLASSES = (1, 2, 3)  # 1: blister, 2: caixa, 3: frasco
SEED = cfg.SEED


def load_all_splits(data_root: Path) -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
    """Carrega e unifica imagens e anotações de train, val e test."""
    meta: Dict[str, Any] = {}
    records: List[Dict[str, Any]] = []
    seen_filenames = set()

    for split in SPLITS:
        split_dir = data_root / split
        ann_path = split_dir / "_annotations.coco.json"
        if not ann_path.exists():
            continue

        with open(ann_path, "r", encoding="utf-8") as f:
            coco = json.load(f)

        if not meta:
            meta = {
                "info": coco.get("info", {}),
                "licenses": coco.get("licenses", []),
                "categories": coco.get("categories", []),
            }

        anns_by_img: Dict[int, List[Dict[str, Any]]] = defaultdict(list)
        for ann in coco.get("annotations", []):
            anns_by_img[int(ann["image_id"])].append(ann)

        for img in coco.get("images", []):
            src_path = split_dir / img["file_name"]
            if not src_path.exists():
                raise FileNotFoundError(f"Imagem ausente no disco: {src_path}")

            file_name = img["file_name"]
            if file_name in seen_filenames:
                file_name = f"{split}_{file_name}"
            seen_filenames.add(file_name)

            img_copy = dict(img)
            img_copy["file_name"] = file_name
            orig_name = img.get("extra", {}).get("name") or file_name

            img_anns = [dict(a) for a in anns_by_img.get(int(img["id"]), [])]
            class_counts = Counter(
                int(a["category_id"])
                for a in img_anns
                if int(a["category_id"]) in VALID_CLASSES
            )

            records.append(
                {
                    "src_path": src_path,
                    "orig_split": split,
                    "group_key": orig_name,
                    "image": img_copy,
                    "annotations": img_anns,
                    "class_counts": class_counts,
                }
            )

    return meta, records


def group_records(records: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Agrupa por nome original para impedir que variações da mesma foto caiam em splits diferentes."""
    grouped: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    for rec in records:
        grouped[rec["group_key"]].append(rec)

    groups = []
    for key, items in grouped.items():
        total_counts = Counter()
        for it in items:
            total_counts.update(it["class_counts"])
        groups.append(
            {
                "group_key": key,
                "items": items,
                "n_images": len(items),
                "class_counts": total_counts,
            }
        )
    return groups


def stratified_split_groups(
    groups: List[Dict[str, Any]],
    ratios: Dict[str, float],
    seed: int = 42,
) -> Dict[str, List[Dict[str, Any]]]:
    """Estratificação iterativa multilabel priorizando classes mais raras."""
    rng = random.Random(seed)
    total_images = sum(g["n_images"] for g in groups)
    total_class_counts = Counter()
    for g in groups:
        total_class_counts.update(g["class_counts"])

    # Metas desejadas por split (imagens e instâncias por classe)
    target_imgs = {s: total_images * r for s, r in ratios.items()}
    target_cls = {
        s: {c: total_class_counts[c] * r for c in VALID_CLASSES}
        for s, r in ratios.items()
    }

    current_imgs = {s: 0 for s in SPLITS}
    current_cls = {s: Counter() for s in SPLITS}
    assigned: Dict[str, List[Dict[str, Any]]] = {s: [] for s in SPLITS}

    remaining = list(groups)
    rng.shuffle(remaining)

    while remaining:
        # Encontra a classe válida ainda presente com menor número de instâncias restantes
        rem_cls_counts = Counter()
        for g in remaining:
            rem_cls_counts.update(g["class_counts"])

        active_classes = [c for c in VALID_CLASSES if rem_cls_counts[c] > 0]
        if active_classes:
            rarest_cls = min(active_classes, key=lambda c: rem_cls_counts[c])
            candidates = [g for g in remaining if g["class_counts"][rarest_cls] > 0]
            # Ordena candidatos que têm mais instâncias da classe rara primeiro
            candidates.sort(key=lambda g: g["class_counts"][rarest_cls], reverse=True)
            chosen_group = candidates[0]

            # Escolhe o split com maior déficit relativo nessa classe rara
            def split_score(s: str) -> Tuple[float, float, float]:
                cls_deficit = (target_cls[s][rarest_cls] - current_cls[s][rarest_cls]) / max(
                    target_cls[s][rarest_cls], 1e-6
                )
                img_deficit = (target_imgs[s] - current_imgs[s]) / max(target_imgs[s], 1e-6)
                return (cls_deficit, img_deficit, rng.random())

            best_split = max(SPLITS, key=split_score)
        else:
            # Imagens sem anotações válidas vão para o split com maior déficit de imagens
            chosen_group = remaining[0]
            best_split = max(
                SPLITS,
                key=lambda s: (target_imgs[s] - current_imgs[s]) / max(target_imgs[s], 1e-6),
            )

        assigned[best_split].extend(chosen_group["items"])
        current_imgs[best_split] += chosen_group["n_images"]
        current_cls[best_split].update(chosen_group["class_counts"])
        remaining.remove(chosen_group)

    return assigned


def write_new_splits(
    data_root: Path,
    meta: Dict[str, Any],
    assigned: Dict[str, List[Dict[str, Any]]],
) -> None:
    """Escreve as novas pastas train/val/test a partir de um diretório temporário."""
    tmp_root = data_root.parent / "images_resplit_tmp"
    if tmp_root.exists():
        shutil.rmtree(tmp_root)

    for split in SPLITS:
        split_dir = tmp_root / split
        split_dir.mkdir(parents=True, exist_ok=True)

        new_images = []
        new_annotations = []
        next_ann_id = 1

        for new_img_id, rec in enumerate(assigned[split]):
            img_entry = dict(rec["image"])
            img_entry["id"] = new_img_id
            new_images.append(img_entry)

            dst_img_path = split_dir / img_entry["file_name"]
            shutil.copy2(rec["src_path"], dst_img_path)

            for ann in rec["annotations"]:
                ann_entry = dict(ann)
                ann_entry["id"] = next_ann_id
                ann_entry["image_id"] = new_img_id
                new_annotations.append(ann_entry)
                next_ann_id += 1

        coco_out = {
            "info": meta.get("info", {}),
            "licenses": meta.get("licenses", []),
            "categories": meta.get("categories", []),
            "images": new_images,
            "annotations": new_annotations,
        }
        with open(split_dir / "_annotations.coco.json", "w", encoding="utf-8") as f:
            json.dump(coco_out, f, indent=2, ensure_ascii=False)

    # Substitui data/images pelo novo split
    shutil.rmtree(data_root)
    tmp_root.rename(data_root)


def print_summary(title: str, data_root: Path) -> None:
    print(f"\n=== {title} ===")
    print(f"{'Split':<6} | {'Imgs':>4} | {'blister(1)':>10} | {'caixa(2)':>8} | {'frasco(3)':>9} | {'Total Anns':>10}")
    print("-" * 62)
    for split in SPLITS:
        ann_path = data_root / split / "_annotations.coco.json"
        if not ann_path.exists():
            continue
        coco = json.load(open(ann_path, "r", encoding="utf-8"))
        c = Counter(
            int(a["category_id"])
            for a in coco["annotations"]
            if int(a["category_id"]) in VALID_CLASSES
        )
        print(
            f"{split:<6} | {len(coco['images']):>4} | {c[1]:>10} | {c[2]:>8} | {c[3]:>9} | {sum(c.values()):>10}"
        )


def main() -> None:
    data_root = cfg.DATA_ROOT
    backup_root = data_root.parent / "images_backup_original"

    if not backup_root.exists():
        print(f"Criando backup do split original em: {backup_root}")
        shutil.copytree(data_root, backup_root)
    else:
        print(f"[INFO] Backup original já existe em {backup_root} (mantido intacto).")

    # Sempre lê a partir do backup original para garantir reprodutibilidade
    print_summary("SPLIT ORIGINAL (Backup)", backup_root)

    meta, records = load_all_splits(backup_root)
    groups = group_records(records)
    assigned = stratified_split_groups(groups, RATIOS, seed=SEED)
    write_new_splits(data_root, meta, assigned)

    print_summary("NOVO SPLIT ESTRATIFICADO (70 / 15 / 15)", data_root)
    print("\nConcluído. Se for rodar o Optuna novamente, apague outputs/optuna_study.db antes.")


if __name__ == "__main__":
    main()
