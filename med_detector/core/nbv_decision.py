import _path  # noqa: F401
import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np

import config as cfg
from core.pointcloud_3d import (
    TargetPointCloud3D,
    extract_roi_pointcloud,
    generate_nbv_candidate_poses,
)


@dataclass
class DetectorOutput:
    bbox_xyxy: List[float]
    label_id: int
    label_name: str
    score: float
    box_std: float = 0.0  # Desvio padrão das caixas (opcional, vindo do WBF/TTA)


@dataclass
class OcrOutput:
    raw_text: str
    matched_drug: Optional[str]
    confidence: float     # Similaridade normalizada [0.0, 1.0] (ex.: rapidfuzz / 100)


@dataclass
class NBVDecision:
    action: str                      # "PROCEED_TO_GRASP" | "TRIGGER_NBV" | "SEARCH_SCAN" | "FALLBACK_BEST_VIEW"
    reason: str
    step: int
    total_uncertainty: float
    uncertainty_breakdown: Dict[str, float]
    target_class: Optional[str]
    matched_drug: Optional[str]
    target_centroid_3d: Optional[List[float]]
    viewing_angle_deg: Optional[float]
    pointcloud_ply: Optional[str]
    next_best_view: Optional[Dict]
    top_candidates: List[Dict]


def compute_uncertainty(
    det: DetectorOutput,
    ocr: OcrOutput,
    viewing_angle_deg: float,
    weights: Optional[Dict[str, float]] = None,
) -> Dict[str, float]:
    """
    Calcula o score de incerteza [0, 1] combinando:
      - u_det : confiança do detector (penaliza faixa típica de oclusão 30%-50%)
      - u_ocr : falha ou baixa confiança na leitura do nome do medicamento
      - u_geom: ângulo de visão oblíquo em relação à normal da superfície
      - u_box : instabilidade espacial da bbox (WBF/TTA)
    """
    w = weights or cfg.NBV_WEIGHTS

    u_det = float(np.clip(1.0 - det.score, 0.0, 1.0))
    # Reforça incerteza quando o score cai na zona ambígua de oclusão parcial
    if 0.35 <= det.score < cfg.NBV_DET_CONF_HIGH:
        u_det = float(np.clip(u_det * 1.15, 0.0, 1.0))

    if not ocr.matched_drug:
        u_ocr = 1.0
    else:
        u_ocr = float(np.clip(1.0 - ocr.confidence, 0.0, 1.0))

    # Ângulos > 70° causam distorção severa e reflexo especular em blister/frasco
    u_geom = float(np.clip(viewing_angle_deg / 70.0, 0.0, 1.0))
    u_box = float(np.clip(det.box_std / 0.15, 0.0, 1.0))

    total = (
        w["det"] * u_det
        + w["ocr"] * u_ocr
        + w["geom"] * u_geom
        + w["box"] * u_box
    )
    return {
        "total": round(float(np.clip(total, 0.0, 1.0)), 4),
        "u_det": round(u_det, 4),
        "u_ocr": round(u_ocr, 4),
        "u_geom": round(u_geom, 4),
        "u_box": round(u_box, 4),
    }


class NBVController:
    """Controlador sequencial de Next-Best-View para percepção ativa no Kinova Jaco."""

    def __init__(
        self,
        max_steps: int = cfg.NBV_MAX_STEPS,
        uncertainty_threshold: float = cfg.NBV_UNCERTAINTY_THRESHOLD,
        min_det_score: float = cfg.NBV_MIN_DET_SCORE,
    ) -> None:
        self.max_steps = max_steps
        self.uncertainty_threshold = uncertainty_threshold
        self.min_det_score = min_det_score
        self.visited_positions: List[np.ndarray] = []
        self.best_step_record: Optional[NBVDecision] = None

    def reset(self) -> None:
        self.visited_positions.clear()
        self.best_step_record = None

    def step(
        self,
        step_idx: int,
        rgb: np.ndarray,
        depth: np.ndarray,
        detections: Sequence[DetectorOutput],
        ocr_results: Sequence[OcrOutput],
        current_cam_pos: Optional[Sequence[float]] = None,
        save_ply: bool = True,
    ) -> NBVDecision:
        if current_cam_pos is not None:
            self.visited_positions.append(np.asarray(current_cam_pos, dtype=np.float32))
        else:
            self.visited_positions.append(np.zeros(3, dtype=np.float32))

        valid_pairs = [
            (d, o) for d, o in zip(detections, ocr_results) if d.score >= self.min_det_score
        ]
        if not valid_pairs:
            return NBVDecision(
                action="SEARCH_SCAN",
                reason="nenhuma_deteccao_acima_do_limiar",
                step=step_idx,
                total_uncertainty=1.0,
                uncertainty_breakdown={"total": 1.0, "u_det": 1.0, "u_ocr": 1.0, "u_geom": 1.0, "u_box": 0.0},
                target_class=None,
                matched_drug=None,
                target_centroid_3d=None,
                viewing_angle_deg=None,
                pointcloud_ply=None,
                next_best_view=None,
                top_candidates=[],
            )

        # Seleciona a detecção principal (maior score)
        det, ocr = max(valid_pairs, key=lambda pair: pair[0].score)

        target_pc: TargetPointCloud3D = extract_roi_pointcloud(
            rgb=rgb, depth=depth, bbox_xyxy=det.bbox_xyxy
        )
        ply_path_str: Optional[str] = None
        if save_ply:
            ply_path = cfg.NBV_OUTPUT_DIR / f"step{step_idx:02d}_{det.label_name}.ply"
            target_pc.save_ply(ply_path)
            ply_path_str = str(ply_path)

        unc = compute_uncertainty(det, ocr, target_pc.viewing_angle_deg)
        candidates = generate_nbv_candidate_poses(
            target_pc, visited_positions=self.visited_positions
        )

        # Identifica o fator dominante da incerteza para log/telemetria
        dominant_key = max(("u_det", "u_ocr", "u_geom", "u_box"), key=lambda k: unc[k])
        reason_map = {
            "u_det": "baixa_confianca_ou_oclusao_parcial",
            "u_ocr": "rotulo_ilegivel_ou_nao_identificado",
            "u_geom": "angulo_de_visao_obliquo",
            "u_box": "instabilidade_espacial_bbox",
        }

        det_ok = det.score >= cfg.NBV_DET_CONF_HIGH
        ocr_ok = bool(ocr.matched_drug) and (ocr.confidence >= cfg.NBV_OCR_CONF_HIGH)
        unc_ok = unc["total"] <= self.uncertainty_threshold

        if det_ok and ocr_ok and unc_ok:
            action = "PROCEED_TO_GRASP"
            reason = "alvo_e_rotulo_confirmados_com_baixa_incerteza"
            next_view = None
        elif step_idx >= self.max_steps:
            action = "FALLBACK_BEST_VIEW"
            reason = f"limite_de_{self.max_steps}_passos_atingido ({reason_map[dominant_key]})"
            next_view = None
        else:
            action = "TRIGGER_NBV"
            reason = reason_map[dominant_key]
            next_view = candidates[0] if candidates else None

        decision = NBVDecision(
            action=action,
            reason=reason,
            step=step_idx,
            total_uncertainty=unc["total"],
            uncertainty_breakdown=unc,
            target_class=det.label_name,
            matched_drug=ocr.matched_drug,
            target_centroid_3d=[round(float(v), 4) for v in target_pc.centroid],
            viewing_angle_deg=round(target_pc.viewing_angle_deg, 2),
            pointcloud_ply=ply_path_str,
            next_best_view=next_view,
            top_candidates=candidates[:3],
        )

        if self.best_step_record is None or decision.total_uncertainty < self.best_step_record.total_uncertainty:
            self.best_step_record = decision

        return decision


def run_demo() -> None:
    """Simula um cenário RGB-D com caixa detectada em ângulo oblíquo e OCR falhando."""
    h, w = 480, 640
    rgb = np.full((h, w, 3), 210, dtype=np.uint8)
    depth = np.full((h, w), 0.65, dtype=np.float32)  # Mesa a 0.65 m

    # Simula uma caixa inclinada na região [220, 160, 420, 320]
    rgb[160:320, 220:420] = [40, 120, 210]
    u_grid = np.linspace(0.38, 0.48, 200, dtype=np.float32)
    depth[160:320, 220:420] = np.tile(u_grid, (160, 1))

    det = DetectorOutput(
        bbox_xyxy=[220.0, 160.0, 420.0, 320.0],
        label_id=2,
        label_name="caixa",
        score=0.68,      # Confiança intermediária (ex.: oclusão parcial de 30%)
        box_std=0.04,
    )
    ocr = OcrOutput(
        raw_text="PARACET...",
        matched_drug="PARACETAMOL",
        confidence=0.48, # OCR ainda incerto por inclinação/oclusão
    )

    controller = NBVController()
    decision = controller.step(
        step_idx=1,
        rgb=rgb,
        depth=depth,
        detections=[det],
        ocr_results=[ocr],
    )

    out_json = cfg.NBV_OUTPUT_DIR / "demo_nbv_decision.json"
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(asdict(decision), f, indent=2, ensure_ascii=False)

    print(json.dumps(asdict(decision), indent=2, ensure_ascii=False))
    print(f"\nNuvem de pontos salva em : {decision.pointcloud_ply}")
    print(f"Relatório JSON salvo em  : {out_json}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Controlador de decisão Next-Best-View (NBV).")
    parser.add_argument("--demo", action="store_true", help="Roda simulação RGB-D + NBV.")
    args = parser.parse_args()
    if args.demo:
        run_demo()
    else:
        print("Use --demo para testar o pipeline 3D + NBV ou importe NBVController no seu loop.")
