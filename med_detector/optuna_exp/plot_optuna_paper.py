import _path  # noqa: F401
import argparse
import math
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import LogFormatterMathtext, MaxNLocator
import numpy as np
import optuna
from optuna.importance import FanovaImportanceEvaluator, get_param_importances
import pandas as pd
import seaborn as sns

import config as cfg

ASSETS_DIR = cfg.BASE_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)

PARAM_LABELS: Dict[str, str] = {
    "optimizer": "Otimizador",
    "learning_rate": "Taxa de Aprendizado (lr)",
    "weight_decay": "Decaimento de Peso (weight_decay)",
    "trainable_backbone_layers": "Camadas Treináveis do Backbone",
    "min_image_size": "Resolução Mínima de Entrada (px)",
}

LOG_PARAMS = {"learning_rate", "weight_decay"}
METRIC_LABEL = r"$\mathrm{mAP}@[0.50:0.95]$"


def configure_paper_style() -> None:
    """Configura tipografia e paleta amigável para daltonismo e impressão P&B."""
    sns.set_theme(style="ticks", context="paper", font_scale=1.15)
    plt.rcParams.update(
        {
            "font.family": "serif",
            "font.serif": ["DejaVu Serif", "Times New Roman", "Liberation Serif"],
            "mathtext.fontset": "stix",
            "axes.edgecolor": "#333333",
            "axes.linewidth": 0.9,
            "axes.grid": True,
            "grid.color": "#cccccc",
            "grid.linestyle": "--",
            "grid.linewidth": 0.6,
            "grid.alpha": 0.7,
            "legend.frameon": True,
            "legend.framealpha": 0.92,
            "legend.edgecolor": "#dddddd",
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.08,
        }
    )


def save_figure(fig: plt.Figure, stem: str) -> None:
    png_path = ASSETS_DIR / f"{stem}.png"
    pdf_path = ASSETS_DIR / f"{stem}.pdf"
    fig.savefig(png_path, dpi=300)
    fig.savefig(pdf_path)
    plt.close(fig)
    print(f"Salvo: {png_path.name} e {pdf_path.name}")


def load_study(db_path: Path, study_name: str | None = None) -> optuna.Study:
    if not db_path.exists():
        raise FileNotFoundError(f"Banco do Optuna não encontrado: {db_path}")

    storage_url = f"sqlite:///{db_path}"
    summaries = optuna.get_all_study_summaries(storage=storage_url)
    if not summaries:
        raise RuntimeError(f"Nenhum estudo encontrado em {db_path}")

    if study_name is None:
        # Seleciona o estudo mais recente (ou o único existente)
        study_name = summaries[-1].study_name
        print(f"Estudo detectado automaticamente: '{study_name}'")

    return optuna.load_study(study_name=study_name, storage=storage_url)


def plot_optimization_history(study: optuna.Study, df: pd.DataFrame) -> None:
    fig, ax = plt.subplots(figsize=(7.2, 4.2))

    completed = df[df["state"] == "COMPLETE"].sort_values("number").copy()
    pruned_rows = []
    for t in study.trials:
        if t.state == optuna.trial.TrialState.PRUNED and t.intermediate_values:
            last_step = max(t.intermediate_values.keys())
            pruned_rows.append((t.number, t.intermediate_values[last_step]))

    if completed.empty:
        print("[AVISO] Nenhum trial completo para plotar o histórico.")
        plt.close(fig)
        return

    completed["best_so_far"] = completed["value"].cummax()

    # Trials completos
    ax.scatter(
        completed["number"],
        completed["value"],
        s=58,
        color="#0072B2",
        edgecolors="white",
        linewidth=0.8,
        zorder=4,
        label="Trial completo",
    )

    # Curva do melhor acumulado
    ax.step(
        completed["number"],
        completed["best_so_far"],
        where="post",
        color="#D55E00",
        linewidth=2.0,
        zorder=3,
        label="Melhor acumulado",
    )

    # Trials podados (último valor reportado antes do pruning)
    if pruned_rows:
        px, py = zip(*pruned_rows)
        ax.scatter(
            px,
            py,
            s=52,
            marker="x",
            color="#7F7F7F",
            linewidths=1.6,
            zorder=3,
            label="Trial podado (última época)",
        )

    # Destaque do melhor trial
    best_row = completed.loc[completed["value"].idxmax()]
    ax.scatter(
        [best_row["number"]],
        [best_row["value"]],
        s=130,
        marker="*",
        color="#D55E00",
        edgecolors="#222222",
        linewidth=0.7,
        zorder=5,
        label=f"Melhor (Trial {int(best_row['number'])}: {best_row['value']:.4f})",
    )

    ax.set_title("Histórico de Otimização Bayesiana (TPE)", pad=10, fontweight="bold")
    ax.set_xlabel("Número do Trial")
    ax.set_ylabel(METRIC_LABEL)
    ax.xaxis.set_major_locator(MaxNLocator(integer=True))
    y_min = max(0.0, min(completed["value"].min(), min((y for _, y in pruned_rows), default=1.0)) - 0.05)
    ax.set_ylim(y_min, min(1.02, completed["value"].max() + 0.06))
    ax.legend(loc="lower right", fontsize=9)
    sns.despine(ax=ax)

    save_figure(fig, "optuna_paper_history")


def plot_pruning_curves(study: optuna.Study) -> None:
    fig, ax = plt.subplots(figsize=(7.2, 4.4))

    trials_with_steps = [t for t in study.trials if t.intermediate_values]
    if not trials_with_steps:
        print("[AVISO] Nenhum valor intermediário registrado para curvas de pruning.")
        plt.close(fig)
        return

    best_num = study.best_trial.number if any(
        t.state == optuna.trial.TrialState.COMPLETE for t in study.trials
    ) else -1

    labeled_complete = False
    labeled_pruned = False
    max_epoch = 1

    for t in trials_with_steps:
        steps = sorted(t.intermediate_values.keys())
        vals = [t.intermediate_values[s] for s in steps]
        max_epoch = max(max_epoch, steps[-1])

        if t.number == best_num:
            ax.plot(
                steps,
                vals,
                color="#D55E00",
                linewidth=2.4,
                marker="o",
                markersize=5,
                zorder=5,
                label=f"Melhor Trial (T{t.number})",
            )
        elif t.state == optuna.trial.TrialState.COMPLETE:
            lbl = "Demais trials completos" if not labeled_complete else None
            labeled_complete = True
            ax.plot(
                steps,
                vals,
                color="#0072B2",
                alpha=0.55,
                linewidth=1.4,
                marker="o",
                markersize=3.5,
                zorder=3,
                label=lbl,
            )
        elif t.state == optuna.trial.TrialState.PRUNED:
            lbl = "Trials podados (MedianPruner)" if not labeled_pruned else None
            labeled_pruned = True
            ax.plot(
                steps,
                vals,
                color="#888888",
                alpha=0.75,
                linestyle="--",
                linewidth=1.3,
                zorder=2,
                label=lbl,
            )
            ax.scatter(
                [steps[-1]],
                [vals[-1]],
                marker="x",
                s=55,
                color="#CC3311",
                linewidths=1.8,
                zorder=4,
            )

    # Marca visual da época de warmup do MedianPruner (n_warmup_steps=3)
    if max_epoch >= 3:
        ax.axvline(3, color="#555555", linestyle=":", linewidth=1.1, alpha=0.8)
        ax.text(
            3.08,
            ax.get_ylim()[0] + 0.02,
            "Início do pruning\n(warm-up = 3 épocas)",
            fontsize=8.5,
            color="#444444",
            va="bottom",
        )

    ax.set_title("Curvas de Validação por Época e Poda Antecipada (Pruning)", pad=10, fontweight="bold")
    ax.set_xlabel("Época")
    ax.set_ylabel(METRIC_LABEL)
    ax.xaxis.set_major_locator(MaxNLocator(integer=True))
    ax.set_xlim(0.8, max_epoch + 0.3)
    ax.legend(loc="lower right", fontsize=9)
    sns.despine(ax=ax)

    save_figure(fig, "optuna_paper_pruning")


def plot_fanova_importance(study: optuna.Study) -> None:
    completed = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
    if len(completed) < 4:
        print(f"[AVISO] Apenas {len(completed)} trials completos — fANOVA requer ao menos 4.")
        return

    try:
        evaluator = FanovaImportanceEvaluator(seed=cfg.SEED)
        importances = get_param_importances(study, evaluator=evaluator)
    except Exception as exc:
        print(f"[AVISO] Não foi possível calcular fANOVA: {exc}")
        return

    if not importances:
        print("[AVISO] Importâncias fANOVA vazias.")
        return

    items = sorted(importances.items(), key=lambda kv: kv[1])
    labels = [PARAM_LABELS.get(k, k) for k, _ in items]
    values = [v * 100.0 for _, v in items]

    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    colors = sns.color_palette("Blues", n_colors=len(values) + 2)[2:]
    bars = ax.barh(labels, values, color=colors, edgecolor="#2B4C7E", linewidth=0.7, height=0.58)

    for bar, val in zip(bars, values):
        ax.text(
            val + 1.2,
            bar.get_y() + bar.get_height() / 2.0,
            f"{val:.1f}%",
            va="center",
            ha="left",
            fontsize=9.5,
            fontweight="bold",
            color="#222222",
        )

    ax.set_title("Importância Relativa dos Hiperparâmetros (fANOVA)", pad=10, fontweight="bold")
    ax.set_xlabel("Importância (%)")
    ax.set_xlim(0, max(values) * 1.18 if max(values) > 0 else 100)
    ax.xaxis.grid(True)
    ax.yaxis.grid(False)
    sns.despine(ax=ax)

    save_figure(fig, "optuna_paper_fanova")


def plot_hyperparameter_slices(study: optuna.Study, df: pd.DataFrame) -> None:
    completed = df[df["state"] == "COMPLETE"].copy()
    if completed.empty:
        print("[AVISO] Nenhum trial completo para gráficos de dispersão.")
        return

    param_cols: List[str] = [c for c in completed.columns if c.startswith("params_")]
    if not param_cols:
        return

    best_num = study.best_trial.number
    n_params = len(param_cols)
    n_cols = 3 if n_params >= 3 else n_params
    n_rows = math.ceil(n_params / n_cols)

    fig, axes = plt.subplots(n_rows, n_cols, figsize=(4.3 * n_cols, 3.6 * n_rows), sharey=True)
    axes_flat = np.atleast_1d(axes).ravel()

    rng = np.random.default_rng(cfg.SEED)

    for idx, col in enumerate(param_cols):
        ax = axes_flat[idx]
        pname = col.replace("params_", "")
        sub = completed[["number", "value", col]].dropna()

        is_best = sub["number"] == best_num
        others = sub[~is_best]
        best = sub[is_best]

        is_categorical = not pd.api.types.is_numeric_dtype(sub[col])

        if is_categorical:
            categories = sorted(sub[col].astype(str).unique())
            cat_map = {c: i for i, c in enumerate(categories)}

            x_oth = np.array([cat_map[str(v)] for v in others[col]], dtype=float)
            x_oth += rng.uniform(-0.08, 0.08, size=len(x_oth))
            ax.scatter(
                x_oth,
                others["value"],
                s=55,
                color="#0072B2",
                alpha=0.85,
                edgecolors="white",
                linewidth=0.7,
                label="Trials",
            )
            if not best.empty:
                x_best = [cat_map[str(v)] for v in best[col]]
                ax.scatter(
                    x_best,
                    best["value"],
                    s=135,
                    marker="*",
                    color="#D55E00",
                    edgecolors="#222222",
                    linewidth=0.7,
                    zorder=5,
                    label="Melhor",
                )
            ax.set_xticks(range(len(categories)))
            ax.set_xticklabels([c.upper() for c in categories])
            ax.set_xlim(-0.5, len(categories) - 0.5)
        else:
            ax.scatter(
                others[col],
                others["value"],
                s=55,
                color="#0072B2",
                alpha=0.85,
                edgecolors="white",
                linewidth=0.7,
                label="Trials",
            )
            if not best.empty:
                ax.scatter(
                    best[col],
                    best["value"],
                    s=135,
                    marker="*",
                    color="#D55E00",
                    edgecolors="#222222",
                    linewidth=0.7,
                    zorder=5,
                    label="Melhor",
                )
            if pname in LOG_PARAMS:
                ax.set_xscale("log")
                ax.xaxis.set_major_formatter(LogFormatterMathtext())
            else:
                ax.xaxis.set_major_locator(MaxNLocator(integer=True))

        ax.set_xlabel(PARAM_LABELS.get(pname, pname), fontsize=9.5)
        if idx % n_cols == 0:
            ax.set_ylabel(METRIC_LABEL)
        sns.despine(ax=ax)

    # Remove eixos extras vazios
    for ax in axes_flat[n_params:]:
        ax.axis("off")

    handles, labels = axes_flat[0].get_legend_handles_labels()
    if handles:
        fig.legend(
            handles,
            labels,
            loc="upper right",
            bbox_to_anchor=(0.99, 0.99),
            ncol=2,
            fontsize=9.5,
        )

    fig.suptitle(
        "Dispersão do Desempenho por Hiperparâmetro (Optuna)",
        fontsize=12.5,
        fontweight="bold",
        y=1.02,
    )
    fig.tight_layout()
    save_figure(fig, "optuna_paper_hyperparams")


def print_latex_summary(study: optuna.Study, df: pd.DataFrame) -> None:
    completed = df[df["state"] == "COMPLETE"]
    pruned = df[df["state"] == "PRUNED"]
    print("\n--- Resumo do Estudo ---")
    print(f"Total de trials: {len(df)} | Completos: {len(completed)} | Podados: {len(pruned)}")
    if not completed.empty:
        bt = study.best_trial
        print(f"Melhor Trial: #{bt.number} | mAP@[0.50:0.95] = {bt.value:.4f}")
        print(f"Hiperparâmetros: {bt.params}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Gera gráficos acadêmicos do estudo Optuna.")
    parser.add_argument(
        "--db",
        type=Path,
        default=cfg.OUTPUT_DIR / "optuna_study.db",
        help="Caminho para o arquivo SQLite do Optuna.",
    )
    parser.add_argument(
        "--study-name",
        type=str,
        default=None,
        help="Nome do estudo (opcional; detecta automaticamente se omitido).",
    )
    args = parser.parse_args()

    configure_paper_style()
    study = load_study(args.db, args.study_name)
    df = study.trials_dataframe()

    print_latex_summary(study, df)
    plot_optimization_history(study, df)
    plot_pruning_curves(study)
    plot_fanova_importance(study)
    plot_hyperparameter_slices(study, df)


if __name__ == "__main__":
    main()
