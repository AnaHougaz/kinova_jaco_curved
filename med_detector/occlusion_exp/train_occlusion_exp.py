import _path  # noqa: F401
import argparse
import csv
import gc
import time
from pathlib import Path
from typing import Dict

import torch
from torch.utils.data import DataLoader
from torchmetrics.detection.mean_ap import MeanAveragePrecision

import config as cfg
from core.dataset import CocoMedicationDataset, collate_fn
from core.model import build_model
from core.train import set_seed, train_one_epoch


def make_grad_scaler(use_amp: bool):
    if hasattr(torch, "amp") and hasattr(torch.amp, "GradScaler"):
        return torch.amp.GradScaler("cuda", enabled=use_amp)
    return torch.cuda.amp.GradScaler(enabled=use_amp)


def clear_vram() -> None:
    gc.collect()
    if torch.cuda.is_available():
        torch.cuda.empty_cache()


@torch.no_grad()
def evaluate_full_metrics(model: torch.nn.Module, loader: DataLoader, device: torch.device) -> Dict[str, float]:
    model.eval()
    metric_coco = MeanAveragePrecision(iou_type="bbox", class_metrics=False)
    metric_70 = MeanAveragePrecision(iou_type="bbox", iou_thresholds=[0.70], class_metrics=False)

    for images, targets in loader:
        images = [img.to(device) for img in images]
        preds = model(images)

        preds_cpu = [{k: v.detach().cpu() for k, v in p.items()} for p in preds]
        targets_cpu = [{k: v.detach().cpu() for k, v in t.items()} for t in targets]

        metric_coco.update(preds_cpu, targets_cpu)
        metric_70.update(preds_cpu, targets_cpu)

    res = metric_coco.compute()
    res70 = metric_70.compute()
    return {
        "map": round(float(res["map"].item()), 4),
        "map_50": round(float(res["map_50"].item()), 4),
        "map_70": round(float(res70["map"].item()), 4),
        "map_75": round(float(res["map_75"].item()), 4),
    }


def append_csv(csv_path: Path, row: Dict[str, object]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "mode",
        "occlusion_pct",
        "epochs",
        "best_epoch",
        "val_map",
        "val_map_50",
        "val_map_70",
        "test_map",
        "test_map_50",
        "test_map_70",
        "test_map_75",
        "train_time_s",
        "checkpoint",
    ]
    file_exists = csv_path.exists()
    with open(csv_path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if not file_exists:
            writer.writeheader()
        writer.writerow(row)


def run_single_experiment(mode: str, occ_pct: int, epochs: int) -> None:
    ds_root = cfg.OCCLUSION_DATASETS_ROOT / mode / f"occ_{occ_pct:02d}"
    if not ds_root.exists():
        raise FileNotFoundError(
            f"Dataset não encontrado: {ds_root}. Rode build_occlusion_datasets.py antes."
        )

    set_seed(cfg.SEED)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    use_amp = bool(cfg.USE_AMP and device.type == "cuda")
    valid_ids = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)

    train_ds = CocoMedicationDataset(
        ds_root / "train", ds_root / "train" / "_annotations.coco.json", valid_ids, is_train=True
    )
    val_ds = CocoMedicationDataset(
        ds_root / "val", ds_root / "val" / "_annotations.coco.json", valid_ids, is_train=False
    )
    test_ds = CocoMedicationDataset(
        ds_root / "test", ds_root / "test" / "_annotations.coco.json", valid_ids, is_train=False
    )

    train_loader = DataLoader(
        train_ds, batch_size=cfg.BATCH_SIZE, shuffle=True, num_workers=2, collate_fn=collate_fn
    )
    val_loader = DataLoader(
        val_ds, batch_size=cfg.BATCH_SIZE, shuffle=False, num_workers=2, collate_fn=collate_fn
    )
    test_loader = DataLoader(
        test_ds, batch_size=cfg.BATCH_SIZE, shuffle=False, num_workers=2, collate_fn=collate_fn
    )

    ckpt_dir = cfg.OUTPUT_DIR / "occlusion_models"
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = ckpt_dir / f"best_{mode}_occ{occ_pct:02d}.pth"

    model = optimizer = scheduler = scaler = None
    try:
        model = build_model(
            model_name=cfg.MODEL_NAME,
            num_classes=cfg.NUM_CLASSES,
            image_size=cfg.IMAGE_SIZE,
            pretrained=True,
            trainable_backbone_layers=getattr(cfg, "TRAINABLE_BACKBONE_LAYERS", 3),
        ).to(device)

        params = [p for p in model.parameters() if p.requires_grad]
        opt_name = getattr(cfg, "OPTIMIZER", "adamw").lower()
        if opt_name == "sgd":
            optimizer = torch.optim.SGD(params, lr=cfg.LEARNING_RATE, momentum=0.9, weight_decay=cfg.WEIGHT_DECAY)
        else:
            optimizer = torch.optim.AdamW(params, lr=cfg.LEARNING_RATE, weight_decay=cfg.WEIGHT_DECAY)

        scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=epochs, eta_min=1e-6)
        scaler = make_grad_scaler(use_amp)

        best_val = {"map": -1.0, "map_50": 0.0, "map_70": 0.0}
        best_epoch = 0
        t_start = time.perf_counter()

        print(f"\n=== Experimento: mode={mode} | oclusão={occ_pct}% | épocas={epochs} ===")
        for ep in range(1, epochs + 1):
            loss = train_one_epoch(model, train_loader, optimizer, scaler, device, use_amp)
            scheduler.step()

            val_m = evaluate_full_metrics(model, val_loader, device)
            print(
                f"  [Ep {ep:02d}/{epochs}] loss={loss:.4f} | "
                f"val mAP={val_m['map']:.4f} | mAP@50={val_m['map_50']:.4f} | mAP@70={val_m['map_70']:.4f}"
            )

            if val_m["map"] > best_val["map"]:
                best_val = val_m
                best_epoch = ep
                torch.save(
                    {
                        "model_name": cfg.MODEL_NAME,
                        "image_size": cfg.IMAGE_SIZE,
                        "mode": mode,
                        "occlusion_pct": occ_pct,
                        "epoch": ep,
                        "model_state_dict": model.state_dict(),
                    },
                    ckpt_path,
                )

        # Carrega melhor checkpoint e avalia no TEST
        best_ckpt = torch.load(ckpt_path, map_location=device)
        model.load_state_dict(best_ckpt["model_state_dict"])
        test_m = evaluate_full_metrics(model, test_loader, device)
        elapsed = round(time.perf_counter() - t_start, 1)

        print(
            f"  -> TEST ({mode} {occ_pct}%): mAP={test_m['map']:.4f} | "
            f"mAP@50={test_m['map_50']:.4f} | mAP@70={test_m['map_70']:.4f} | "
            f"mAP@75={test_m['map_75']:.4f} ({elapsed}s)"
        )

        append_csv(
            cfg.OCC_CSV_PATH,
            {
                "mode": mode,
                "occlusion_pct": occ_pct,
                "epochs": epochs,
                "best_epoch": best_epoch,
                "val_map": best_val["map"],
                "val_map_50": best_val["map_50"],
                "val_map_70": best_val["map_70"],
                "test_map": test_m["map"],
                "test_map_50": test_m["map_50"],
                "test_map_70": test_m["map_70"],
                "test_map_75": test_m["map_75"],
                "train_time_s": elapsed,
                "checkpoint": str(ckpt_path.relative_to(cfg.BASE_DIR)),
            },
        )
    finally:
        del model, optimizer, scheduler, scaler, train_loader, val_loader, test_loader
        clear_vram()


def main() -> None:
    parser = argparse.ArgumentParser(description="Treina modelos nos datasets de oclusão e salva CSV.")
    parser.add_argument("--modes", nargs="+", default=list(cfg.OCCLUSION_MODES))
    parser.add_argument("--ratios", type=float, nargs="+", default=list(cfg.OCCLUSION_RATIOS))
    parser.add_argument("--epochs", type=int, default=cfg.OCC_TRAIN_EPOCHS)
    parser.add_argument("--mixed", action="store_true", help="Treina usando a pasta 'mixed'.")
    args = parser.parse_args()

    modes = ["mixed"] if args.mixed else args.modes
    for mode in modes:
        for ratio in args.ratios:
            pct = int(round(ratio * 100))
            run_single_experiment(mode=mode, occ_pct=pct, epochs=args.epochs)

    print(f"\nCSV atualizado em: {cfg.OCC_CSV_PATH}")


if __name__ == "__main__":
    main()
