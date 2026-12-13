import _path  # noqa: F401
import gc
import json
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import optuna
from optuna.importance import FanovaImportanceEvaluator
from optuna.visualization.matplotlib import (
    plot_optimization_history,
    plot_param_importances,
)
import torch
from torch.utils.data import DataLoader

import config as cfg
from core.dataset import CocoMedicationDataset, collate_fn
from core.model import build_model
from core.train import evaluate_map, set_seed, train_one_epoch

N_TRIALS = 10
TRIAL_EPOCHS = 10
TRIAL_BATCH_SIZE = 2
ASSETS_DIR = cfg.BASE_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)


def make_grad_scaler(use_amp: bool):
    if hasattr(torch, "amp") and hasattr(torch.amp, "GradScaler"):
        return torch.amp.GradScaler("cuda", enabled=use_amp)
    return torch.cuda.amp.GradScaler(enabled=use_amp)


def clear_vram() -> None:
    gc.collect()
    if torch.cuda.is_available():
        torch.cuda.empty_cache()


def objective(trial: optuna.Trial) -> float:
    set_seed(cfg.SEED + trial.number)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    use_amp = bool(cfg.USE_AMP and device.type == "cuda")

    optimizer_name = trial.suggest_categorical("optimizer", ["adamw", "sgd"])
    lr = trial.suggest_float(
        "learning_rate",
        5e-5 if optimizer_name == "adamw" else 1e-3,
        1e-3 if optimizer_name == "adamw" else 2e-2,
        log=True,
    )
    weight_decay = trial.suggest_float("weight_decay", 1e-5, 1e-2, log=True)
    trainable_layers = trial.suggest_int("trainable_backbone_layers", 2, 4)
    min_size = trial.suggest_categorical("min_image_size", [480, 512, 600])

    print(
        f"\n[Trial {trial.number:02d}] opt={optimizer_name} | lr={lr:.2e} | "
        f"wd={weight_decay:.2e} | layers={trainable_layers} | min_size={min_size}"
    )

    valid_ids = tuple(k for k in cfg.CLASS_NAMES.keys() if k > 0)
    train_ds = CocoMedicationDataset(cfg.TRAIN_IMG_DIR, cfg.TRAIN_ANN_FILE, valid_ids, is_train=True)
    val_ds = CocoMedicationDataset(cfg.VAL_IMG_DIR, cfg.VAL_ANN_FILE, valid_ids, is_train=False)

    train_loader = DataLoader(
        train_ds,
        batch_size=TRIAL_BATCH_SIZE,
        shuffle=True,
        num_workers=2,
        collate_fn=collate_fn,
        pin_memory=(device.type == "cuda"),
    )
    val_loader = DataLoader(
        val_ds,
        batch_size=TRIAL_BATCH_SIZE,
        shuffle=False,
        num_workers=2,
        collate_fn=collate_fn,
        pin_memory=(device.type == "cuda"),
    )

    model = optimizer = scheduler = scaler = None
    try:
        model = build_model(
            model_name=cfg.MODEL_NAME,
            num_classes=cfg.NUM_CLASSES,
            image_size=(min_size, 720),
            pretrained=True,
            trainable_backbone_layers=trainable_layers,
        ).to(device)

        params = [p for p in model.parameters() if p.requires_grad]
        if optimizer_name == "adamw":
            optimizer = torch.optim.AdamW(params, lr=lr, weight_decay=weight_decay)
        else:
            optimizer = torch.optim.SGD(params, lr=lr, momentum=0.9, weight_decay=weight_decay)

        scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
            optimizer, T_max=TRIAL_EPOCHS, eta_min=1e-6
        )
        scaler = make_grad_scaler(use_amp)

        best_map = 0.0
        best_map50 = 0.0
        best_map75 = 0.0

        for epoch in range(1, TRIAL_EPOCHS + 1):
            t0 = time.perf_counter()
            train_loss = train_one_epoch(model, train_loader, optimizer, scaler, device, use_amp)
            scheduler.step()

            metrics = evaluate_map(model, val_loader, device) or {
                "map": 0.0,
                "map_50": 0.0,
                "map_75": 0.0,
            }
            cur_map = metrics["map"]
            cur_map50 = metrics["map_50"]
            cur_map75 = metrics["map_75"]
            elapsed = time.perf_counter() - t0

            if cur_map > best_map:
                best_map = cur_map
                best_map50 = cur_map50
                best_map75 = cur_map75

            print(
                f"  [T{trial.number:02d} | Ep {epoch:02d}/{TRIAL_EPOCHS}] "
                f"{elapsed:5.1f}s | loss={train_loss:.4f} | "
                f"mAP@50:95={cur_map:.4f} | mAP@50={cur_map50:.4f} | mAP@75={cur_map75:.4f}"
            )

            trial.report(cur_map, step=epoch)
            if trial.should_prune():
                print(f"  -> Trial {trial.number:02d} podado na época {epoch}.")
                raise optuna.TrialPruned()

        trial.set_user_attr("best_map_50", best_map50)
        trial.set_user_attr("best_map_75", best_map75)
        return best_map

    except torch.OutOfMemoryError:
        print(f"  -> [OOM] Trial {trial.number:02d} excedeu a VRAM e foi podado.")
        raise optuna.TrialPruned()

    finally:
        del model, optimizer, scheduler, scaler, train_loader, val_loader
        clear_vram()


def save_optuna_plots(study: optuna.Study) -> None:
    ax1 = plot_optimization_history(study)
    ax1.set_title("Histórico de Otimização (Optuna — mAP@[0.50:0.95])")
    ax1.set_ylabel("mAP@[0.50:0.95]")
    plt.tight_layout()
    plt.savefig(ASSETS_DIR / "optuna_history.png", dpi=200)
    plt.close()

    completed = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
    if len(completed) >= 4:
        evaluator = FanovaImportanceEvaluator(seed=cfg.SEED)
        ax2 = plot_param_importances(study, evaluator=evaluator)
        ax2.set_title("Importância dos Hiperparâmetros (fANOVA — mAP@[0.50:0.95])")
        plt.tight_layout()
        plt.savefig(ASSETS_DIR / "optuna_fanova_importance.png", dpi=200)
        plt.close()
        print(f"Gráficos salvos em: {ASSETS_DIR}")
    else:
        print("Poucos trials completos para calcular fANOVA (mínimo recomendado: 4).")


def main() -> None:
    storage_url = f"sqlite:///{cfg.OUTPUT_DIR / 'optuna_study.db'}"
    study = optuna.create_study(
        study_name="med_detector_fasterrcnn_map50_95",
        direction="maximize",
        sampler=optuna.samplers.TPESampler(seed=cfg.SEED),
        pruner=optuna.pruners.MedianPruner(n_startup_trials=3, n_warmup_steps=3),
        storage=storage_url,
        load_if_exists=True,
    )

    # Conta apenas o que falta para completar N_TRIALS caso retome do SQLite
    already_done = len(
        [t for t in study.trials if t.state in (optuna.trial.TrialState.COMPLETE, optuna.trial.TrialState.PRUNED)]
    )
    remaining = max(0, N_TRIALS - already_done)
    if remaining > 0:
        study.optimize(objective, n_trials=remaining)

    best_trial = study.best_trial
    best_info = {
        "metric": "mAP@[0.50:0.95]",
        "best_map": round(study.best_value, 4),
        "best_map_50": round(best_trial.user_attrs.get("best_map_50", 0.0), 4),
        "best_map_75": round(best_trial.user_attrs.get("best_map_75", 0.0), 4),
        "best_trial_number": best_trial.number,
        "best_params": study.best_params,
    }

    out_path = cfg.OUTPUT_DIR / "best_optuna_params.json"
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(best_info, f, indent=2)

    print("\nMelhores hiperparâmetros encontrados:")
    print(json.dumps(best_info, indent=2))
    save_optuna_plots(study)


if __name__ == "__main__":
    main()
