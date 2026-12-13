import _path  # noqa: F401
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np
import torch
from ensemble_boxes import weighted_boxes_fusion
from PIL import Image
from torchvision.transforms import functional as F

import config as cfg
from core.model import build_model

ASSETS_DIR = cfg.BASE_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)


class BackboneEigenCAM:
    """Extrai Eigen-CAM (1ª componente principal via SVD) da última camada do backbone."""

    def __init__(self, model: torch.nn.Module) -> None:
        self.activations = None
        # Compatível com ResNet50-FPN e MobileNetV3-FPN do Torchvision
        target_layer = model.backbone.body
        self.hook = target_layer.register_forward_hook(self._save_activation)

    def _save_activation(self, module, inputs, output):
        # FPN body retorna OrderedDict de mapas de características; pega o mais semântico
        if isinstance(output, dict):
            self.activations = list(output.values())[-1].detach()
        else:
            self.activations = output.detach()

    def generate(self, img_shape_hw: Tuple[int, int]) -> np.ndarray:
        act = self.activations[0].cpu().numpy()  # (C, H, W)
        c, h, w = act.shape
        reshaped = act.reshape(c, -1)
        reshaped = reshaped - reshaped.mean(axis=1, keepdims=True)
        _, _, vt = np.linalg.svd(reshaped, full_matrices=False)
        cam = vt[0].reshape(h, w)
        cam = np.maximum(cam, 0)
        if cam.max() > 0:
            cam = cam / cam.max()
        cam_resized = cv2.resize(cam, (img_shape_hw[1], img_shape_hw[0]))
        return np.uint8(255 * cam_resized)

    def close(self) -> None:
        self.hook.remove()


@torch.no_grad()
def predict_with_wbf_tta(
    model: torch.nn.Module,
    image_pil: Image.Image,
    device: torch.device,
    iou_thr: float = 0.55,
    skip_box_thr: float = 0.25,
):
    """Roda inferência na imagem original + flip horizontal e funde com WBF."""
    w, h = image_pil.size
    img_orig = F.to_tensor(image_pil).to(device)
    img_flip = F.hflip(img_orig)

    out_orig = model([img_orig])[0]
    out_flip = model([img_flip])[0]

    def norm_boxes(boxes_t: torch.Tensor, flipped: bool = False) -> List[List[float]]:
        b = boxes_t.cpu().numpy().copy()
        if len(b) == 0:
            return []
        if flipped:
            x1_old = b[:, 0].copy()
            x2_old = b[:, 2].copy()
            b[:, 0] = w - x2_old
            b[:, 2] = w - x1_old
        b[:, [0, 2]] = np.clip(b[:, [0, 2]] / w, 0.0, 1.0)
        b[:, [1, 3]] = np.clip(b[:, [1, 3]] / h, 0.0, 1.0)
        return b.tolist()

    boxes_list = [norm_boxes(out_orig["boxes"], False), norm_boxes(out_flip["boxes"], True)]
    scores_list = [out_orig["scores"].cpu().numpy().tolist(), out_flip["scores"].cpu().numpy().tolist()]
    labels_list = [out_orig["labels"].cpu().numpy().tolist(), out_flip["labels"].cpu().numpy().tolist()]

    boxes, scores, labels = weighted_boxes_fusion(
        boxes_list,
        scores_list,
        labels_list,
        weights=[1.0, 1.0],
        iou_thr=iou_thr,
        skip_box_thr=skip_box_thr,
    )

    if len(boxes) > 0:
        boxes[:, [0, 2]] *= w
        boxes[:, [1, 3]] *= h
    return boxes, scores, labels.astype(int)


def run_demo(image_path: Path, output_name: str = "pred_wbf_xai.png") -> None:
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    ckpt = torch.load(cfg.OUTPUT_DIR / "best_model.pth", map_location=device)

    model = build_model(
        model_name=ckpt.get("model_name", cfg.MODEL_NAME),
        num_classes=cfg.NUM_CLASSES,
        image_size=tuple(ckpt.get("image_size", cfg.IMAGE_SIZE)),
        pretrained=False,
    ).to(device)
    model.load_state_dict(ckpt["model_state_dict"])
    model.eval()

    image_pil = Image.open(image_path).convert("RGB")
    img_bgr = cv2.cvtColor(np.array(image_pil), cv2.COLOR_RGB2BGR)

    # 1. Gera mapa Eigen-CAM na imagem original
    cam_extractor = BackboneEigenCAM(model)
    with torch.no_grad():
        _ = model([F.to_tensor(image_pil).to(device)])
    heatmap_gray = cam_extractor.generate(img_bgr.shape[:2])
    cam_extractor.close()

    heatmap_color = cv2.applyColorMap(heatmap_gray, cv2.COLORMAP_JET)
    xai_overlay = cv2.addWeighted(img_bgr, 0.6, heatmap_color, 0.4, 0)

    # 2. Gera detecções fundidas com WBF (TTA)
    boxes, scores, labels = predict_with_wbf_tta(model, image_pil, device)
    det_img = img_bgr.copy()
    for box, score, label in zip(boxes, scores, labels):
        if score < cfg.SCORE_THRESHOLD:
            continue
        x1, y1, x2, y2 = map(int, box)
        cls_name = cfg.CLASS_NAMES.get(int(label), str(label))
        cv2.rectangle(det_img, (x1, y1), (x2, y2), (0, 220, 100), 2)
        cv2.putText(
            det_img, f"{cls_name} {score:.2f}", (x1, max(20, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 100), 2,
        )

    combined = np.hstack([det_img, xai_overlay])
    out_path = ASSETS_DIR / output_name
    cv2.imwrite(str(out_path), combined)
    print(f"Imagem WBF + Eigen-CAM salva em: {out_path}")


if __name__ == "__main__":
    test_imgs = sorted(cfg.TEST_IMG_DIR.glob("*.*"))
    imgs = [p for p in test_imgs if p.suffix.lower() in {".jpg", ".jpeg", ".png"}]
    if not imgs:
        raise FileNotFoundError(f"Nenhuma imagem encontrada em {cfg.TEST_IMG_DIR}")
    for i, img_p in enumerate(imgs[:3], start=1):
        run_demo(img_p, output_name=f"pred_wbf_xai_{i}.png")