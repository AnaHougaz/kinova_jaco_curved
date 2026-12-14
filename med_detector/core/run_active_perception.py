import _path  # noqa: F401
import argparse
import inspect
import json
from dataclasses import asdict
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np
import torch
from PIL import Image

import config as cfg
from core.model import build_model
from core.nbv_decision import DetectorOutput, NBVController, OcrOutput
from core.pointcloud_3d import load_hand_eye_matrix

DEFAULT_DRUG_VOCAB = [
    "PARACETAMOL",
    "IBUPROFENO",
    "DIPIRONA",
    "AMOXICILINA",
    "OMEPRAZOL",
    "LOSARTANA",
    "METFORMINA",
    "DORFLEX",
    "NEOSALDINA",
    "BUSCOPAN",
    "BENUGRIP",
    "ALLEGRA",
    "MICOFENOLATO",
]


def load_detector_from_checkpoint(weights_path: Path, device: torch.device):
    if not weights_path.exists():
        raise FileNotFoundError(f"Checkpoint não encontrado: {weights_path}")

    ckpt = torch.load(weights_path, map_location=device)
    model_name = ckpt.get("model_name", cfg.MODEL_NAME)
    image_size = tuple(ckpt.get("image_size", cfg.IMAGE_SIZE))
    class_names = ckpt.get("class_names", cfg.CLASS_NAMES)
    exp_tag = ckpt.get("experiment_tag", weights_path.stem)

    model = build_model(
        model_name=model_name,
        num_classes=len(class_names),
        image_size=image_size,
        pretrained=False,
        trainable_backbone_layers=cfg.TRAINABLE_BACKBONE_LAYERS,
    ).to(device)
    model.load_state_dict(ckpt["model_state_dict"])
    model.eval()
    print(f"[Detector] Checkpoint: {weights_path} (tag={exp_tag}, modelo={model_name})")
    return model, class_names


@torch.no_grad()
def detect_objects(
    model,
    rgb: np.ndarray,
    class_names: dict,
    device: torch.device,
    score_thresh: float = cfg.NBV_MIN_DET_SCORE,
    use_wbf: bool = False,
) -> List[DetectorOutput]:
    """Roda inferência no frame RGB (padrão ou WBF/TTA se disponível)."""
    if use_wbf:
        try:
            import core.infer_wbf_xai as wbf_mod
            for fn_name in ("predict_wbf", "run_wbf_inference", "infer_with_wbf"):
                fn = getattr(wbf_mod, fn_name, None)
                if callable(fn):
                    res = fn(model, rgb, device=device)
                    boxes, scores, labels = res[:3]
                    stds = res[3] if len(res) > 3 else [0.02] * len(boxes)
                    outputs = []
                    for box, sc, lb, st in zip(boxes, scores, labels, stds):
                        if float(sc) >= score_thresh:
                            lid = int(lb)
                            outputs.append(
                                DetectorOutput(
                                    bbox_xyxy=[float(v) for v in box],
                                    label_id=lid,
                                    label_name=class_names.get(lid, str(lid)),
                                    score=float(sc),
                                    box_std=float(st),
                                )
                            )
                    return outputs
        except Exception as exc:
            print(f"[AVISO] Fallback de WBF para inferência direta ({exc})")

    tensor = torch.from_numpy(rgb).permute(2, 0, 1).float().div(255.0).to(device)
    pred = model([tensor])[0]

    boxes = pred["boxes"].detach().cpu().numpy()
    scores = pred["scores"].detach().cpu().numpy()
    labels = pred["labels"].detach().cpu().numpy()

    outputs: List[DetectorOutput] = []
    for box, sc, lb in zip(boxes, scores, labels):
        if float(sc) < score_thresh:
            continue
        lid = int(lb)
        outputs.append(
            DetectorOutput(
                bbox_xyxy=[round(float(v), 2) for v in box],
                label_id=lid,
                label_name=class_names.get(lid, str(lid)),
                score=round(float(sc), 4),
                box_std=0.0,
            )
        )
    return outputs


def _fuzzy_match_vocab(text: str, vocab: Sequence[str]) -> Tuple[Optional[str], float]:
    cleaned = " ".join(text.upper().split())
    if not cleaned:
        return None, 0.0
    try:
        from rapidfuzz import fuzz, process
        match = process.extractOne(cleaned, list(vocab), scorer=fuzz.WRatio)
        if match:
            return str(match[0]), round(float(match[1]) / 100.0, 4)
    except ImportError:
        import difflib
        best_word, best_ratio = None, 0.0
        for item in vocab:
            r = difflib.SequenceMatcher(None, cleaned, item.upper()).ratio()
            if r > best_ratio:
                best_word, best_ratio = item, r
        return best_word, round(best_ratio, 4)
    return None, 0.0


class MedicationOcrRunner:
    """Conecta o core/infer_ocr.py existente (ou PaddleOCR/EasyOCR) ao pipeline NBV."""

    def __init__(self, vocab: Sequence[str] = DEFAULT_DRUG_VOCAB) -> None:
        self.vocab = list(vocab)
        self._custom_fn = None
        self._paddle = None
        self._easy = None

        try:
            import core.infer_ocr as ocr_mod
            for fn_name in ("read_roi_ocr", "run_ocr_on_crop", "extract_medication_ocr", "ocr_crop"):
                fn = getattr(ocr_mod, fn_name, None)
                if callable(fn):
                    self._custom_fn = fn
                    print(f"[OCR] Conectado à função {fn_name} de core/infer_ocr.py")
                    return
        except Exception:
            pass

        try:
            from paddleocr import PaddleOCR
            self._paddle = PaddleOCR(use_angle_cls=True, lang="pt", show_log=False)
            print("[OCR] Backend ativo: PaddleOCR + rapidfuzz")
            return
        except Exception:
            pass

        try:
            import easyocr
            self._easy = easyocr.Reader(["pt", "en"], gpu=torch.cuda.is_available())
            print("[OCR] Backend ativo: EasyOCR + rapidfuzz")
        except Exception:
            print("[AVISO] Nenhum engine OCR instalado; retornando texto vazio.")

    def read_crop(self, crop_rgb: np.ndarray) -> OcrOutput:
        if crop_rgb.size == 0:
            return OcrOutput(raw_text="", matched_drug=None, confidence=0.0)

        if self._custom_fn is not None:
            sig = inspect.signature(self._custom_fn)
            if "vocab" in sig.parameters:
                res = self._custom_fn(crop_rgb, vocab=self.vocab)
            else:
                res = self._custom_fn(crop_rgb)
            if isinstance(res, dict):
                raw = str(res.get("raw_text", res.get("text", "")))
                drug = res.get("matched_drug", res.get("match"))
                conf = float(res.get("confidence", res.get("score", 0.0)))
                if conf > 1.0:
                    conf /= 100.0
                return OcrOutput(raw_text=raw, matched_drug=drug, confidence=round(conf, 4))

        # Varre 0°, 90°, 180°, 270° para invariância a orientação da embalagem
        rotations = [
            crop_rgb,
            cv2.rotate(crop_rgb, cv2.ROTATE_90_CLOCKWISE),
            cv2.rotate(crop_rgb, cv2.ROTATE_180),
            cv2.rotate(crop_rgb, cv2.ROTATE_90_COUNTERCLOCKWISE),
        ]
        best_out = OcrOutput(raw_text="", matched_drug=None, confidence=0.0)

        for rot_img in rotations:
            texts: List[str] = []
            if self._paddle is not None:
                res = self._paddle.ocr(rot_img, cls=True)
                for block in (res or []):
                    for line in (block or []):
                        if len(line) >= 2:
                            texts.append(str(line[1][0]))
            elif self._easy is not None:
                texts = [str(t) for t in self._easy.readtext(rot_img, detail=0)]

            joined = " ".join(texts).strip()
            matched, conf = _fuzzy_match_vocab(joined, self.vocab)
            if conf >= best_out.confidence:
                best_out = OcrOutput(raw_text=joined, matched_drug=matched, confidence=conf)
            if best_out.confidence >= cfg.NBV_OCR_CONF_HIGH:
                break

        return best_out


def synthesize_tabletop_depth(
    rgb_shape: Tuple[int, int],
    detections: Sequence[DetectorOutput],
    table_depth_m: float = 0.62,
    object_height_m: float = 0.06,
) -> np.ndarray:
    """Gera mapa de profundidade sintético (m) quando não há sensor RGB-D conectado."""
    h, w = rgb_shape
    depth = np.full((h, w), table_depth_m, dtype=np.float32)
    for det in detections:
        x1, y1, x2, y2 = [int(round(v)) for v in det.bbox_xyxy]
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w, x2), min(h, y2)
        if x2 > x1 and y2 > y1:
            # Pequena inclinação simulada na face superior da embalagem
            ramp = np.linspace(
                table_depth_m - object_height_m - 0.015,
                table_depth_m - object_height_m + 0.015,
                x2 - x1,
                dtype=np.float32,
            )
            depth[y1:y2, x1:x2] = np.tile(ramp, (y2 - y1, 1))
    return depth


def save_annotated_2d(
    rgb: np.ndarray,
    detections: Sequence[DetectorOutput],
    ocr_results: Sequence[OcrOutput],
    decision,
    out_path: Path,
) -> None:
    vis = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    for det, ocr in zip(detections, ocr_results):
        x1, y1, x2, y2 = [int(round(v)) for v in det.bbox_xyxy]
        color = (0, 210, 90) if decision.action == "PROCEED_TO_GRASP" else (0, 165, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        label = f"{det.label_name} ({det.score:.2f}) | OCR: {ocr.matched_drug or '?'} ({ocr.confidence:.2f})"
        cv2.putText(vis, label, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2)

    banner = f"NBV: {decision.action} | U={decision.total_uncertainty:.2f} | {decision.reason}"
    cv2.putText(vis, banner, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), vis)


def main() -> None:
    parser = argparse.ArgumentParser(description="Percepção Ativa (Detector + OCR + NBV 3D).")
    parser.add_argument("--image", type=Path, required=True, help="Caminho da imagem RGB.")
    parser.add_argument("--depth", type=Path, default=None, help="Mapa de profundidade (.npy ou .png 16-bit).")
    parser.add_argument("--weights", type=Path, default=None, help="Checkpoint .pth do detector.")
    parser.add_argument("--hand-eye", type=Path, default=None, help="Matriz 4x4 T_base_cam (.npy ou .json).")
    parser.add_argument("--step", type=int, default=1, help="Índice do passo atual no loop NBV.")
    parser.add_argument("--use-wbf", action="store_true", help="Usa WBF/TTA se disponível em infer_wbf_xai.py.")
    args = parser.parse_args()

    device = torch.device(cfg.DEVICE if (cfg.DEVICE == "cuda" and torch.cuda.is_available()) else "cpu")
    weights_path = args.weights or cfg.get_checkpoint_paths()["best_weights"]

    rgb = np.array(Image.open(args.image).convert("RGB"))
    model, class_names = load_detector_from_checkpoint(weights_path, device)
    detections = detect_objects(model, rgb, class_names, device, use_wbf=args.use_wbf)

    ocr_runner = MedicationOcrRunner()
    ocr_results: List[OcrOutput] = []
    for det in detections:
        x1, y1, x2, y2 = [int(round(v)) for v in det.bbox_xyxy]
        crop = rgb[max(0, y1):min(rgb.shape[0], y2), max(0, x1):min(rgb.shape[1], x2)]
        ocr_results.append(ocr_runner.read_crop(crop))

    if args.depth is not None:
        if args.depth.suffix.lower() == ".npy":
            depth = np.load(args.depth).astype(np.float32)
        else:
            depth = cv2.imread(str(args.depth), cv2.IMREAD_UNCHANGED).astype(np.float32)
    else:
        print("[Profundidade] --depth não informado; usando mapa de profundidade sintético de bancada.")
        depth = synthesize_tabletop_depth(rgb.shape[:2], detections)

    T_bc = load_hand_eye_matrix(args.hand_eye)
    controller = NBVController(T_base_cam=T_bc)
    decision = controller.step(
        step_idx=args.step,
        rgb=rgb,
        depth=depth,
        detections=detections,
        ocr_results=ocr_results,
        save_ply=True,
        ply_frame="base",
    )

    out_json = cfg.NBV_OUTPUT_DIR / "active_perception_decision.json"
    out_img = cfg.NBV_OUTPUT_DIR / "active_perception_2d.png"
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(asdict(decision), f, indent=2, ensure_ascii=False)
    save_annotated_2d(rgb, detections, ocr_results, decision, out_img)

    print(json.dumps(asdict(decision), indent=2, ensure_ascii=False))
    print(f"\nImagem 2D salva em       : {out_img}")
    print(f"Nuvem de pontos (.ply)   : {decision.pointcloud_ply}")
    print(f"Decisão NBV (.json)      : {out_json}")


if __name__ == "__main__":
    main()
