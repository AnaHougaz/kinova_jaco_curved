import _path  # noqa: F401
import argparse
import json
from pathlib import Path
from typing import Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
import numpy as np

import config as cfg
from core.pointcloud_3d import load_hand_eye_matrix


def load_ply_ascii(ply_path: Path) -> Tuple[np.ndarray, np.ndarray]:
    """Lê nuvem de pontos colorida de arquivo PLY ASCII."""
    pts, cols = [], []
    in_header = True
    with open(ply_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if in_header:
                if line == "end_header":
                    in_header = False
                continue
            if not line:
                continue
            parts = line.split()
            pts.append([float(parts[0]), float(parts[1]), float(parts[2])])
            if len(parts) >= 6:
                cols.append([int(parts[3]) / 255.0, int(parts[4]) / 255.0, int(parts[5]) / 255.0])
            else:
                cols.append([0.2, 0.6, 0.9])
    return np.asarray(pts, dtype=np.float32), np.asarray(cols, dtype=np.float32)


def plot_nbv_scene(
    ply_path: Path,
    decision_json: Optional[Path] = None,
    out_path: Optional[Path] = None,
) -> Path:
    pts, cols = load_ply_ascii(ply_path)
    centroid = np.mean(pts, axis=0)

    decision = None
    if decision_json and decision_json.exists():
        with open(decision_json, "r", encoding="utf-8") as f:
            raw_dec = json.load(f)
        if isinstance(raw_dec, list):
            valid = [d for d in raw_dec if d.get("target_centroid_base_3d")]
            decision = valid[-1] if valid else (raw_dec[-1] if raw_dec else None)
        else:
            decision = raw_dec

    T_bc = load_hand_eye_matrix()
    cam_origin_base = T_bc[:3, 3]
    cam_z_base = T_bc[:3, 2]

    fig = plt.figure(figsize=(14, 6.4))

    # --- Painel 1: Cena 3D (Nuvem de Pontos + Normal + Poses Candidatas) ---
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    step_sub = max(1, len(pts) // 2500)
    ax3d.scatter(
        pts[::step_sub, 0],
        pts[::step_sub, 1],
        pts[::step_sub, 2],
        c=cols[::step_sub],
        s=10,
        alpha=0.85,
        label="Nuvem ROI (.ply)",
    )
    ax3d.scatter(*centroid, color="crimson", s=70, marker="o", label="Centroide 3D")

    # Câmera atual no frame base_link
    ax3d.scatter(*cam_origin_base, color="black", s=85, marker="^", label="Câmera Atual")
    ax3d.quiver(
        cam_origin_base[0], cam_origin_base[1], cam_origin_base[2],
        cam_z_base[0], cam_z_base[1], cam_z_base[2],
        length=0.14, color="black", linewidth=1.8,
    )

    candidates = []
    best_nbv = None
    if decision:
        normal_base = decision.get("surface_normal_base")
        if normal_base:
            nb = np.asarray(normal_base, dtype=np.float32)
            ax3d.quiver(
                centroid[0], centroid[1], centroid[2],
                nb[0], nb[1], nb[2],
                length=0.14, color="deepskyblue", linewidth=2.4, label="Normal Superfície",
            )
        candidates = decision.get("top_candidates", [])
        best_nbv = decision.get("next_best_view")

    if candidates:
        cand_pos = np.array([c["position_base_xyz"] for c in candidates], dtype=np.float32)
        cand_scores = np.array([c["info_gain_score"] for c in candidates], dtype=np.float32)
        sc = ax3d.scatter(
            cand_pos[:, 0], cand_pos[:, 1], cand_pos[:, 2],
            c=cand_scores, cmap="viridis", s=65, marker="D", label="Candidatas NBV",
        )
        fig.colorbar(sc, ax=ax3d, shrink=0.65, pad=0.08, label="Info Gain Score")

        for c in candidates:
            p = np.asarray(c["position_base_xyz"], dtype=np.float32)
            look_dir = (centroid - p) / (np.linalg.norm(centroid - p) + 1e-8)
            ax3d.quiver(
                p[0], p[1], p[2],
                look_dir[0], look_dir[1], look_dir[2],
                length=0.09, color="teal", alpha=0.75,
            )

    if best_nbv:
        bp = np.asarray(best_nbv["position_base_xyz"], dtype=np.float32)
        ax3d.scatter(*bp, color="gold", edgecolor="black", s=180, marker="*", zorder=10, label="#1 Next-Best-View")
        ax3d.plot(
            [cam_origin_base[0], bp[0]],
            [cam_origin_base[1], bp[1]],
            [cam_origin_base[2], bp[2]],
            "--", color="darkorange", linewidth=1.8, label="Trajetória NBV",
        )

    ax3d.set_title("Cena 3D (Frame base_link Kinova Jaco)", fontweight="bold")
    ax3d.set_xlabel("X base (m)")
    ax3d.set_ylabel("Y base (m)")
    ax3d.set_zlabel("Z base (m)")
    ax3d.legend(loc="upper left", fontsize=8)

    # --- Painel 2: Vista Superior XY + Envelope de Alcance Kinova Jaco ---
    ax2d = fig.add_subplot(1, 2, 2)
    theta = np.linspace(0, 2 * np.pi, 200)
    bounds = cfg.NBV_WORKSPACE_BOUNDS_BASE
    ax2d.plot(bounds["r_xy_max"] * np.cos(theta), bounds["r_xy_max"] * np.sin(theta), "k--", alpha=0.45, label="Alcance Máx. Jaco")
    ax2d.plot(bounds["r_xy_min"] * np.cos(theta), bounds["r_xy_min"] * np.sin(theta), "r:", alpha=0.45, label="Raio Mín. Base")
    ax2d.scatter(0.0, 0.0, color="dimgray", s=90, marker="s", label="Base Kinova Jaco (0,0)")

    ax2d.scatter(pts[::step_sub, 0], pts[::step_sub, 1], c=cols[::step_sub], s=8, alpha=0.8)
    ax2d.scatter(centroid[0], centroid[1], color="crimson", s=70, label="Alvo 3D")
    ax2d.scatter(cam_origin_base[0], cam_origin_base[1], color="black", s=80, marker="^", label="Câmera Atual")

    if candidates:
        cand_pos = np.array([c["position_base_xyz"] for c in candidates], dtype=np.float32)
        ax2d.scatter(cand_pos[:, 0], cand_pos[:, 1], color="teal", s=55, marker="D", label="Candidatas")
    if best_nbv:
        bp = np.asarray(best_nbv["position_base_xyz"], dtype=np.float32)
        ax2d.scatter(bp[0], bp[1], color="gold", edgecolor="black", s=170, marker="*", zorder=10, label="#1 Next-Best-View")
        ax2d.annotate(
            "",
            xy=(bp[0], bp[1]),
            xytext=(cam_origin_base[0], cam_origin_base[1]),
            arrowprops=dict(arrowstyle="->", color="darkorange", lw=2.0, ls="--"),
        )

    ax2d.set_aspect("equal", adjustable="box")
    ax2d.set_xlim(-bounds["r_xy_max"] - 0.1, bounds["r_xy_max"] + 0.1)
    ax2d.set_ylim(-bounds["r_xy_max"] - 0.1, bounds["r_xy_max"] + 0.1)
    ax2d.grid(True, linestyle=":", alpha=0.5)
    ax2d.set_title("Vista Superior XY & Envelope Kinova Jaco", fontweight="bold")
    ax2d.set_xlabel("X base (m)")
    ax2d.set_ylabel("Y base (m)")
    ax2d.legend(loc="lower left", fontsize=8)

    plt.tight_layout()
    save_file = out_path or (cfg.NBV_OUTPUT_DIR / "nbv_3d_scene.png")
    save_file.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(save_file, dpi=200)
    plt.close(fig)
    print(f"Visualização 3D salva em: {save_file}")
    return save_file


def main() -> None:
    parser = argparse.ArgumentParser(description="Visualiza nuvem .ply e poses NBV em 3D.")
    parser.add_argument("--ply", type=Path, default=cfg.NBV_OUTPUT_DIR / "step01_caixa_base.ply")
    parser.add_argument("--decision", type=Path, default=cfg.NBV_OUTPUT_DIR / "active_perception_decision.json")
    parser.add_argument("--out", type=Path, default=cfg.NBV_OUTPUT_DIR / "nbv_3d_scene.png")
    args = parser.parse_args()

    plot_nbv_scene(ply_path=args.ply, decision_json=args.decision, out_path=args.out)


if __name__ == "__main__":
    main()
