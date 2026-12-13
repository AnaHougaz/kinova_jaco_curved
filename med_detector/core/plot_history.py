import _path  # noqa: F401
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import config as cfg

HISTORY_PATH = cfg.OUTPUT_DIR / "history.json"
OUT_PATH = cfg.BASE_DIR / "assets" / "curvas_treino.png"
OUT_PATH.parent.mkdir(parents=True, exist_ok=True)


def main() -> None:
    if not HISTORY_PATH.exists():
        raise FileNotFoundError(
            f"Arquivo não encontrado: {HISTORY_PATH}. Rode train.py antes."
        )

    with open(HISTORY_PATH, "r", encoding="utf-8") as f:
        history = json.load(f)

    if not history:
        raise ValueError("history.json está vazio.")

    epochs = [h["epoch"] for h in history]
    train_loss = [h["train_loss"] for h in history]
    val_loss = [h["val_loss"] for h in history]

    map_epochs = []
    map_all = []
    map_50 = []
    map_75 = []

    for h in history:
        m = h.get("map_metrics")
        if m:
            map_epochs.append(h["epoch"])
            map_all.append(m["map"])
            map_50.append(m["map_50"])
            map_75.append(m["map_75"])

    fig, axes = plt.subplots(1, 2, figsize=(13, 5))

    # Painel 1: Loss
    axes[0].plot(epochs, train_loss, marker="o", markersize=3, label="Train Loss")
    axes[0].plot(epochs, val_loss, marker="s", markersize=3, label="Val Loss")
    axes[0].set_title("Curvas de Perda (Loss)")
    axes[0].set_xlabel("Época")
    axes[0].set_ylabel("Loss Total")
    axes[0].grid(True, linestyle="--", alpha=0.4)
    axes[0].legend()

    # Painel 2: Métricas COCO mAP
    if map_epochs:
        axes[1].plot(map_epochs, map_all, marker="o", markersize=3, label="mAP@[0.50:0.95]")
        axes[1].plot(map_epochs, map_50, marker="s", markersize=3, label="mAP@50")
        axes[1].plot(map_epochs, map_75, marker="^", markersize=3, label="mAP@75")

        best_idx = max(range(len(map_all)), key=lambda i: map_all[i])
        best_ep = map_epochs[best_idx]
        best_val = map_all[best_idx]

        axes[1].axvline(best_ep, color="gray", linestyle=":", alpha=0.8)
        axes[1].annotate(
            f"Melhor ép. {best_ep}\nmAP={best_val:.4f}",
            xy=(best_ep, best_val),
            xytext=(best_ep, max(0.05, best_val - 0.12)),
            arrowprops={"arrowstyle": "->", "color": "gray"},
            fontsize=9,
            ha="center",
        )
        axes[1].set_ylim(0.0, 1.05)
    else:
        axes[1].text(
            0.5, 0.5, "Sem métricas mAP registradas",
            ha="center", va="center", transform=axes[1].transAxes,
        )

    axes[1].set_title("Métricas de Validação (COCO)")
    axes[1].set_xlabel("Época")
    axes[1].set_ylabel("Score")
    axes[1].grid(True, linestyle="--", alpha=0.4)
    axes[1].legend()

    plt.suptitle(f"Treinamento — {cfg.MODEL_NAME}", fontsize=13, fontweight="bold")
    plt.tight_layout()
    plt.savefig(OUT_PATH, dpi=200)
    plt.close()

    print(f"Gráfico salvo em: {OUT_PATH}")

    if map_epochs:
        best_rec = max(
            (h for h in history if h.get("map_metrics")),
            key=lambda h: h["map_metrics"]["map"],
        )
        m = best_rec["map_metrics"]
        print("\nResumo da melhor época (por mAP@[0.50:0.95]) para o README.md:")
        print(
            f"| **Validação (Época {best_rec['epoch']})** | "
            f"`{best_rec['val_loss']:.4f}` | `{m['map']:.4f}` | "
            f"`{m['map_50']:.4f}` | `{m['map_75']:.4f}` |"
        )


if __name__ == "__main__":
    main()
