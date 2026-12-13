import _path  # noqa: F401
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
import seaborn as sns

import config as cfg

ASSETS_DIR = cfg.BASE_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)


def main() -> None:
    csv_path = cfg.OCC_CSV_PATH
    if not csv_path.exists():
        raise FileNotFoundError(f"CSV não encontrado: {csv_path}. Rode train_occlusion_exp.py antes.")

    df = pd.read_csv(csv_path)
    # Se houver múltiplas rodadas do mesmo (mode, occlusion_pct), mantém a mais recente
    df = df.drop_duplicates(subset=["mode", "occlusion_pct"], keep="last")
    df = df.sort_values(["mode", "occlusion_pct"])

    sns.set_theme(style="ticks", context="paper", font_scale=1.15)
    plt.rcParams.update({"font.family": "serif", "grid.linestyle": "--", "grid.alpha": 0.6})

    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.6), sharey=True)
    palette = sns.color_palette("colorblind", n_colors=df["mode"].nunique())

    for ax, col, title in [
        (axes[0], "test_map_50", "Desempenho no Teste — mAP@50"),
        (axes[1], "test_map_70", "Desempenho no Teste — mAP@70"),
    ]:
        for color, (mode, grp) in zip(palette, df.groupby("mode")):
            ax.plot(
                grp["occlusion_pct"],
                grp[col],
                marker="o",
                linewidth=2.2,
                markersize=6,
                label=mode,
                color=color,
            )
        ax.set_title(title, fontweight="bold", pad=8)
        ax.set_xlabel("Oclusão da BBox (%)")
        ax.set_ylim(0.0, 1.05)
        ax.grid(True)
        sns.despine(ax=ax)

    axes[0].set_ylabel("Score no Conjunto de Teste")
    axes[1].legend(title="Tipo de Oclusão", loc="lower left")

    fig.suptitle("Comparativo de Oclusão Parcial por Tipo e Porcentagem", fontsize=13, fontweight="bold")
    fig.tight_layout()

    png_out = ASSETS_DIR / "occlusion_comparison_map50_map70.png"
    pdf_out = ASSETS_DIR / "occlusion_comparison_map50_map70.pdf"
    fig.savefig(png_out, dpi=300)
    fig.savefig(pdf_out)
    plt.close(fig)

    print(f"Gráficos salvos em: {png_out} e {pdf_out}")
    print("\nTabela resumo (Teste):")
    print(df[["mode", "occlusion_pct", "test_map", "test_map_50", "test_map_70", "test_map_75"]].to_string(index=False))


if __name__ == "__main__":
    main()
