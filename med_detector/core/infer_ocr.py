import _path  # noqa: F401
import argparse
from difflib import SequenceMatcher
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np
import torch
from PIL import Image
from torchvision.transforms import functional as F

import config as cfg
from core.model import build_model

try:
    from rapidfuzz import fuzz, process as rf_process
    HAS_RAPIDFUZZ = True
except ImportError:
    HAS_RAPIDFUZZ = False

DEFAULT_MED_LIST = [
    "PARACETAMOL",
    "DIPIRONA",
    "IBUPROFENO",
    "AMOXICILINA",
    "OMEPRAZOL",
    "LOSARTANA",
    "METFORMINA",
    "DORFLEX",
    "NEOSALDINA",
    "BUSCOPAN",
    "MICOFENOLATO",
]


class GenericOCR:
    """Wrapper unificado: tenta PaddleOCR e faz fallback automático para EasyOCR."""

    def __init__(self, prefer: str = "paddle") -> None:
        self.backend = None
        self.engine = None

        if prefer == "paddle":
            try:
                from paddleocr import PaddleOCR
                self.engine = PaddleOCR(use_angle_cls=True, lang="pt", show_log=False)
                self.backend = "paddleocr"
                print("[OCR] Usando PaddleOCR (pt).")
                return
            except Exception as exc:
                print(f"[OCR] PaddleOCR indisponível ({exc}). Tentando EasyOCR...")

        try:
            import easyocr
            use_gpu = torch.cuda.is_available()
            self.engine = easyocr.Reader(["pt"], gpu=use_gpu)
            self.backend = "easyocr"
            print(f"[OCR] Usando EasyOCR (pt | gpu={use_gpu}).")
        except Exception as exc:
            raise RuntimeError(
                "Nenhum motor OCR disponível. Instale `pip install easyocr rapidfuzz` "
                "ou `pip install paddlepaddle paddleocr rapidfuzz`."
            ) from exc

    def _read_single(self, crop_bgr: np.ndarray) -> List[Tuple[str, float]]:
        results: List[Tuple[str, float]] = []
        if self.backend == "paddleocr":
            out = self.engine.ocr(crop_bgr, cls=True)
            if out and out[0]:
                for line in out[0]:
                    txt, conf = line[1][0], float(line[1][1])
                    if txt.strip():
                        results.append((txt.strip(), conf))
        else:
            crop_rgb = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2RGB)
            out = self.engine.readtext(crop_rgb)
            for _, txt, conf in out:
                if txt.strip():
                    results.append((txt.strip(), float(conf)))
        return results

    def read_with_rotation_fallback(self, crop_bgr: np.ndarray) -> List[Tuple[str, float]]:
        """Lê na orientação original; se vazio, testa rotações 90°, 180° e 270°."""
        res = self._read_single(crop_bgr)
        if res:
            return res

        for rot in (cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_180, cv2.ROTATE_90_COUNTERCLOCKWISE):
            rotated = cv2.rotate(crop_bgr, rot)
            res = self._read_single(rotated)
            if res:
                return res
        return []


def fuzzy_match_med(raw_text: str, candidates: List[str], threshold: float = 65.0) -> Tuple[str, float]:
    clean = " ".join(raw_text.upper().split())
    if not clean:
        return "NAO_LEGIVEL", 0.0

    if HAS_RAPIDFUZZ:
        best = rf_process.extractOne(clean, candidates, scorer=fuzz.partial_ratio)
        if best and best[1] >= threshold:
            return str(best[0]), round(float(best[1]), 1)
        return "NAO_CONFIRMADO", round(float(best[1]) if best else 0.0, 1)

    best_name, best_score = "NAO_CONFIRMADO", 0.0
    for cand in candidates:
        score = SequenceMatcher(None, clean, cand).ratio() * 100.0
        if score > best_score:
            best_score = score
            best_name = cand
    return (best_name if best_score >= threshold else "NAO_CONFIRMADO"), round(best_score, 1)


def main() -> None:
    parser = argparse.ArgumentParser(description="Inferência Faster R-CNN + OCR genérico + Fuzzy Matching.")
    parser.add_argument("--image", type=Path, required=True, help="Caminho da imagem para inferência.")
    parser.add_argument("--checkpoint", type=Path, default=cfg.OUTPUT_DIR / "best_model.pth")
    parser.add_argument("--ocr", choices=["paddle", "easyocr"], default="paddle")
    parser.add_argument("--threshold", type=float, default=cfg.SCORE_THRESHOLD)
    args = parser.parse_args()

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    ckpt = torch.load(args.checkpoint, map_location=device)
    model = build_model(
        model_name=ckpt.get("model_name", cfg.MODEL_NAME),
        num_classes=cfg.NUM_CLASSES,
        image_size=tuple(ckpt.get("image_size", cfg.IMAGE_SIZE)),
        pretrained=False,
    ).to(device)
    model.load_state_dict(ckpt["model_state_dict"])
    model.eval()

    ocr = GenericOCR(prefer=args.ocr)

    img_pil = Image.open(args.image).convert("RGB")
    img_bgr = cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)
    h, w = img_bgr.shape[:2]

    with torch.no_grad():
        pred = model([F.to_tensor(img_pil).to(device)])[0]

    boxes = pred["boxes"].cpu().numpy()
    scores = pred["scores"].cpu().numpy()
    labels = pred["labels"].cpu().numpy()

    vis = img_bgr.copy()
    for i, (box, score, label) in enumerate(zip(boxes, scores, labels), start=1):
        if score < args.threshold:
            continue
        x1, y1, x2, y2 = [int(round(v)) for v in box]
        pad_x = int((x2 - x1) * 0.08)
        pad_y = int((y2 - y1) * 0.08)
        cx1, cy1 = max(0, x1 - pad_x), max(0, y1 - pad_y)
        cx2, cy2 = min(w, x2 + pad_x), min(h, y2 + pad_y)

        crop = img_bgr[cy1:cy2, cx1:cx2]
        texts = ocr.read_with_rotation_fallback(crop)
        joined = " ".join(t for t, _ in texts)
        matched_name, match_score = fuzzy_match_med(joined, DEFAULT_MED_LIST)

        cls_name = cfg.CLASS_NAMES.get(int(label), str(label))
        nbv_action = "CONFIRMAR" if match_score >= 65.0 else "ACIONAR_NBV"
        print(
            f"[Det #{i}] classe={cls_name} ({score:.2f}) | OCR='{joined}' | "
            f"match={matched_name} ({match_score}%) -> {nbv_action}"
        )

        color = (0, 200, 90) if nbv_action == "CONFIRMAR" else (0, 165, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        tag = f"{cls_name} {score:.2f} | {matched_name} ({match_score:.0f}%)"
        cv2.putText(vis, tag, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    out_path = cfg.BASE_DIR / "assets" / f"ocr_result_{args.image.stem}.png"
    cv2.imwrite(str(out_path), vis)
    print(f"Resultado visual salvo em: {out_path}")


if __name__ == "__main__":
    main()
