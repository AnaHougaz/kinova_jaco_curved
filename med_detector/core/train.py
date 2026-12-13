import _path  # noqa: F401
import json
import random
from typing import Dict, Optional

import numpy as np
import torch
from torch.utils.data import DataLoader
from tqdm import tqdm

import config as cfg
from core.dataset import CocoMedicationDataset, collate_fn
from core.model import build_model

try:
    from torchmetrics.detection.mean_ap import MeanAveragePrecision
    HAS_TORCHMETRICS = True
except ImportError:
    HAS_TORCHMETRICS = False


def set_seed(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


def train_one_epoch(model, loader, optimizer, scaler, device, use_amp: bool) -> float:
    model.train()
    running_loss = 0.0
    steps = 0

    for images, targets in tqdm(loader, desc="Treino", leave=False):
        images = [img.to(device) for img in images]
        targets = [{k: v.to(device) for k, v in t.items()} for t in targets]

        optimizer.zero_grad(set_to_none=True)

        with torch.cuda.amp.autocast(enabled=use_amp):
            loss_dict = model(images, targets)
            losses = sum(loss for loss in loss_dict.values())

        if not torch.isfinite(losses):
            print(f"[AVISO] Loss não-finita ({losses.item()}); pulando batch.")
            continue

        scaler.scale(losses).backward()
        if cfg.GRAD_CLIP_NORM > 0:
            scaler.unscale_(optimizer)
            torch.nn.utils.clip_grad_norm_(model.parameters(), cfg.GRAD_CLIP_NORM)
        scaler.step(optimizer)
        scaler.update()

        running_loss += float(losses.item())
        steps += 1

    return running_loss / max(steps, 1)


@torch.no_grad()
def evaluate_loss(model, loader, device, use_amp: bool) -> float:
    model.train()
    running_loss = 0.0
    steps = 0

    for images, targets in tqdm(loader, desc="Val Loss", leave=False):
        images = [img.to(device) for img in images]
        targets = [{k: v.to(device) for k, v in t.items()} for t in targets]

        with torch.cuda.amp.autocast(enabled=use_amp):
            loss_dict = model(images, targets)
            losses = sum(loss for loss in loss_dict.values())

        running_loss += float(losses.item())
        steps += 1

    return running_loss / max(steps, 1)


@torch.no_grad()
def evaluate_map(model, loader, device) -> Optional[Dict[str, float]]:
    if not HAS_TORCHMETRICS:
        return None

    model.eval()
    metric = MeanAveragePrecision(iou_type="bbox", class_metrics=True)

    for images, targets in tqdm(loader, desc="Val mAP", leave=False):
        images = [img.to(device) for img in images]
        preds = model(images)

        preds_cpu = [{k: v.detach().cpu() for k, v in p.items()} for p in preds]
        targets_cpu = [
            {"boxes": t["boxes"].cpu(), "labels": t["labels"].cpu()} for t in targets
        ]
        metric.update(preds_cpu, targets_cpu)

    res = metric.compute()
    return {
        "map": float(res["map"].item()),
        "map_50": float(res["map_50"].item()),
        "map_75": float(res["map_75"].item()),
    }


def main() -> None:
    set_seed(cfg.SEED)

    device = torch.device(
        cfg.DEVICE if (cfg.DEVICE == "cuda" and torch.cuda.is_available()) else "cpu"
    )
    use_amp = bool(cfg.USE_AMP and device.type == "cuda")

    ckpt_info = cfg.get_checkpoint_paths(data_root=cfg.DATA_ROOT)
    exp_tag = ckpt_info["tag"]
    best_path = ckpt_info["best_weights"]
    last_path = ckpt_info["last_weights"]
    history_path = ckpt_info["history_json"]

    dataset_meta = {
        "experiment_tag": exp_tag,
        "data_root": str(cfg.DATA_ROOT),
        "train_img_dir": str(cfg.TRAIN_IMG_DIR),
        "val_img_dir": str(cfg.VAL_IMG_DIR),
        "test_img_dir": str(cfg.TEST_IMG_DIR),
        "train_ann_file": str(cfg.TRAIN_ANN_FILE),
        "val_ann_file": str(cfg.VAL_ANN_FILE),
        "test_ann_file": str(cfg.TEST_ANN_FILE),
    }

    print("=" * 72)
    print(f"RUN / EXPERIMENTO : {exp_tag}")
    print(f"DATASET ROOT      : {cfg.DATA_ROOT}")
    print(f"  - TRAIN         : {cfg.TRAIN_IMG_DIR}")
    print(f"  - VAL           : {cfg.VAL_IMG_DIR}")
    print(f"  - TEST          : {cfg.TEST_IMG_DIR}")
    print(f"CHECKPOINTS CRIADOS NESTE RUN:")
    print(f"  - BEST (.pth)   : {best_path}")
    print(f"  - LAST (.pth)   : {last_path}")
    print(f"  - HISTORY (.json): {history_path}")
    print(f"MODELO / DEVICE   : {cfg.MODEL_NAME} | {device} | AMP={use_amp}")
    print("=" * 72)

    valid_ids = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)

    train_ds = CocoMedicationDataset(
        img_dir=cfg.TRAIN_IMG_DIR,
        ann_file=cfg.TRAIN_ANN_FILE,
        valid_category_ids=valid_ids,
        is_train=True,
        hflip_prob=cfg.HFLIP_PROB,
        color_jitter_prob=cfg.COLOR_JITTER_PROB,
    )
    val_ds = CocoMedicationDataset(
        img_dir=cfg.VAL_IMG_DIR,
        ann_file=cfg.VAL_ANN_FILE,
        valid_category_ids=valid_ids,
        is_train=False,
    )

    print(f"Imagens carregadas -> Treino: {len(train_ds)} | Validação: {len(val_ds)}\n")

    train_loader = DataLoader(
        train_ds,
        batch_size=cfg.BATCH_SIZE,
        shuffle=True,
        num_workers=cfg.NUM_WORKERS,
        collate_fn=collate_fn,
        pin_memory=(device.type == "cuda"),
    )
    val_loader = DataLoader(
        val_ds,
        batch_size=cfg.BATCH_SIZE,
        shuffle=False,
        num_workers=cfg.NUM_WORKERS,
        collate_fn=collate_fn,
        pin_memory=(device.type == "cuda"),
    )

    model = build_model(
        model_name=cfg.MODEL_NAME,
        num_classes=cfg.NUM_CLASSES,
        image_size=cfg.IMAGE_SIZE,
        pretrained=cfg.PRETRAINED,
        trainable_backbone_layers=cfg.TRAINABLE_BACKBONE_LAYERS,
    ).to(device)

    params = [p for p in model.parameters() if p.requires_grad]
    if cfg.OPTIMIZER.lower() == "adamw":
        optimizer = torch.optim.AdamW(
            params, lr=cfg.LEARNING_RATE, weight_decay=cfg.WEIGHT_DECAY
        )
    elif cfg.OPTIMIZER.lower() == "sgd":
        optimizer = torch.optim.SGD(
            params,
            lr=cfg.LEARNING_RATE,
            momentum=cfg.MOMENTUM,
            weight_decay=cfg.WEIGHT_DECAY,
        )
    else:
        raise ValueError(f"OPTIMIZER desconhecido: {cfg.OPTIMIZER}")

    if cfg.LR_SCHEDULER == "cosine":
        scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
            optimizer, T_max=cfg.EPOCHS, eta_min=cfg.LR_MIN
        )
    else:
        scheduler = torch.optim.lr_scheduler.StepLR(
            optimizer, step_size=cfg.LR_STEP_SIZE, gamma=cfg.LR_GAMMA
        )

    scaler = torch.cuda.amp.GradScaler(enabled=use_amp)

    best_score = -1.0 if HAS_TORCHMETRICS else float("inf")
    history = []

    for epoch in range(1, cfg.EPOCHS + 1):
        train_loss = train_one_epoch(model, train_loader, optimizer, scaler, device, use_amp)
        val_loss = evaluate_loss(model, val_loader, device, use_amp)
        scheduler.step()

        map_metrics = None
        if HAS_TORCHMETRICS and (epoch % cfg.EVAL_MAP_EVERY == 0):
            map_metrics = evaluate_map(model, val_loader, device)

        lr_now = optimizer.param_groups[0]["lr"]
        record = {
            "epoch": epoch,
            "lr": lr_now,
            "train_loss": train_loss,
            "val_loss": val_loss,
            "map_metrics": map_metrics,
        }
        history.append(record)

        msg = (
            f"[Época {epoch:02d}/{cfg.EPOCHS}] "
            f"lr={lr_now:.2e} | train_loss={train_loss:.4f} | val_loss={val_loss:.4f}"
        )
        if map_metrics:
            msg += f" | mAP={map_metrics['map']:.4f} | mAP@50={map_metrics['map_50']:.4f}"
        print(msg)

        checkpoint = {
            "epoch": epoch,
            "experiment_tag": exp_tag,
            "dataset": dataset_meta,
            "model_name": cfg.MODEL_NAME,
            "image_size": cfg.IMAGE_SIZE,
            "class_names": cfg.CLASS_NAMES,
            "model_state_dict": model.state_dict(),
            "optimizer_state_dict": optimizer.state_dict(),
            "val_loss": val_loss,
            "map_metrics": map_metrics,
        }

        torch.save(checkpoint, last_path)

        is_best = False
        if map_metrics is not None:
            if map_metrics["map_50"] > best_score:
                best_score = map_metrics["map_50"]
                is_best = True
        elif val_loss < best_score:
            best_score = val_loss
            is_best = True

        if is_best:
            torch.save(checkpoint, best_path)
            print(f"  -> Novo melhor modelo salvo em {best_path}")

        with open(history_path, "w", encoding="utf-8") as f:
            json.dump(
                {"experiment_tag": exp_tag, "dataset": dataset_meta, "history": history},
                f,
                indent=2,
            )

    # Avaliação final no conjunto de teste (se existir)
    if cfg.TEST_ANN_FILE.exists() and HAS_TORCHMETRICS:
        print("\n" + "=" * 72)
        print(f"AVALIAÇÃO NO TESTE | Experimento: {exp_tag}")
        print(f"Checkpoint carregado : {best_path}")
        print(f"Dataset de teste     : {cfg.TEST_IMG_DIR}")
        print("=" * 72)
        best_ckpt = torch.load(best_path, map_location=device)
        model.load_state_dict(best_ckpt["model_state_dict"])
        test_ds = CocoMedicationDataset(
            img_dir=cfg.TEST_IMG_DIR,
            ann_file=cfg.TEST_ANN_FILE,
            valid_category_ids=valid_ids,
            is_train=False,
        )
        test_loader = DataLoader(
            test_ds,
            batch_size=cfg.BATCH_SIZE,
            shuffle=False,
            num_workers=cfg.NUM_WORKERS,
            collate_fn=collate_fn,
        )
        test_metrics = evaluate_map(model, test_loader, device)
        print("Métricas no TESTE:", test_metrics)


if __name__ == "__main__":
    main()
