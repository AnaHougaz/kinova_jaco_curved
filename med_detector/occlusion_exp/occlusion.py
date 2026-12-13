import _path  # noqa: F401
import random
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

VALID_SIDES = ("left", "right", "top", "bottom")
VALID_MODES = ("patch", "noise", "mean", "black")


def occlude_bbox(
    image_np: np.ndarray,
    bbox_xyxy: Sequence[float],
    occ_ratio: float,
    mode: str = "patch",
    side: str = "random",
    rng: Optional[random.Random] = None,
) -> Tuple[np.ndarray, Optional[Tuple[int, int, int, int]]]:
    """
    Cobre exatamente `occ_ratio` (0.0 a 0.9) da área da bbox a partir de uma borda.

    Retorna:
      (imagem_ocluida, (ox1, oy1, ox2, oy2))
    """
    if occ_ratio <= 0.0:
        return image_np.copy(), None

    occ_ratio = min(float(occ_ratio), 0.95)
    rng = rng or random.Random()
    img = image_np.copy()
    h_img, w_img = img.shape[:2]

    x1, y1, x2, y2 = [int(round(v)) for v in bbox_xyxy]
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(w_img, x2), min(h_img, y2)
    bw, bh = x2 - x1, y2 - y1
    if bw < 2 or bh < 2:
        return img, None

    chosen_side = rng.choice(VALID_SIDES) if side == "random" else side
    if chosen_side == "left":
        ox1, oy1, ox2, oy2 = x1, y1, x1 + max(1, int(round(bw * occ_ratio))), y2
    elif chosen_side == "right":
        ox1, oy1, ox2, oy2 = x2 - max(1, int(round(bw * occ_ratio))), y1, x2, y2
    elif chosen_side == "top":
        ox1, oy1, ox2, oy2 = x1, y1, x2, y1 + max(1, int(round(bh * occ_ratio)))
    elif chosen_side == "bottom":
        ox1, oy1, ox2, oy2 = x1, y2 - max(1, int(round(bh * occ_ratio))), x2, y2
    else:
        raise ValueError(f"Borda inválida '{chosen_side}'. Use {VALID_SIDES} ou 'random'.")

    ow, oh = ox2 - ox1, oy2 - oy1
    if ow <= 0 or oh <= 0:
        return img, None

    if mode == "black":
        fill = np.zeros((oh, ow, 3), dtype=np.uint8)
    elif mode == "mean":
        mean_col = img.mean(axis=(0, 1)).astype(np.uint8)
        fill = np.full((oh, ow, 3), mean_col, dtype=np.uint8)
    elif mode == "noise":
        np_rng = np.random.default_rng(rng.randint(0, 10**6))
        fill = np_rng.integers(0, 256, size=(oh, ow, 3), dtype=np.uint8)
    elif mode == "patch":
        # Recorta região fora da bbox para simular oclusão natural pela bancada/objeto
        candidates = []
        if x1 >= 24:
            candidates.append(img[:, :x1])
        if (w_img - x2) >= 24:
            candidates.append(img[:, x2:])
        if y1 >= 24:
            candidates.append(img[:y1, :])
        if (h_img - y2) >= 24:
            candidates.append(img[y2:, :])

        if candidates:
            bg = rng.choice(candidates)
            fill = cv2.resize(bg, (ow, oh), interpolation=cv2.INTER_LINEAR)
        else:
            mean_col = img.mean(axis=(0, 1)).astype(np.uint8)
            fill = np.full((oh, ow, 3), mean_col, dtype=np.uint8)
    else:
        raise ValueError(f"Modo inválido '{mode}'. Use {VALID_MODES}.")

    img[oy1:oy2, ox1:ox2] = fill
    return img, (ox1, oy1, ox2, oy2)


def apply_random_occlusion_aug(
    image_np: np.ndarray,
    boxes_xyxy: Sequence[Sequence[float]],
    prob: float = 0.35,
    ratio_range: Tuple[float, float] = (0.10, 0.35),
    modes: Sequence[str] = ("patch", "noise"),
    rng: Optional[random.Random] = None,
) -> Tuple[np.ndarray, List[Tuple[int, int, int, int]]]:
    """Aplica oclusão aleatória por bbox durante o treino (augmentation)."""
    rng = rng or random.Random()
    img = image_np.copy()
    occ_rects: List[Tuple[int, int, int, int]] = []

    for box in boxes_xyxy:
        if rng.random() < prob:
            ratio = rng.uniform(ratio_range[0], ratio_range[1])
            mode = rng.choice(list(modes))
            img, rect = occlude_bbox(img, box, occ_ratio=ratio, mode=mode, side="random", rng=rng)
            if rect is not None:
                occ_rects.append(rect)

    return img, occ_rects
