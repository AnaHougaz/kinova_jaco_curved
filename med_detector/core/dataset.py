import _path  # noqa: F401
import json
from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple

import albumentations as A
import numpy as np
import torch
from PIL import Image
from torch.utils.data import Dataset
from torchvision.transforms import functional as F

from occlusion_exp.occlusion import apply_random_occlusion_aug


def build_transforms(is_train: bool) -> A.Compose:
    if is_train:
        transforms = [
            A.HorizontalFlip(p=0.5),
            A.RandomBrightnessContrast(brightness_limit=0.25, contrast_limit=0.25, p=0.5),
            A.HueSaturationValue(hue_shift_limit=10, sat_shift_limit=20, val_shift_limit=20, p=0.3),
            A.OneOf(
                [
                    A.MotionBlur(blur_limit=5, p=1.0),
                    A.GaussianBlur(blur_limit=(3, 5), p=1.0),
                ],
                p=0.25,
            ),
            A.Perspective(scale=(0.02, 0.06), p=0.3),
            A.GaussNoise(p=0.2),
        ]
    else:
        transforms = []

    return A.Compose(
        transforms,
        bbox_params=A.BboxParams(
            format="pascal_voc",
            label_fields=["class_labels"],
            min_visibility=0.2,
            clip=True,
        ),
    )


class CocoMedicationDataset(Dataset):
    """Dataset PyTorch para COCO com Albumentations e oclusão parcial opcional no treino."""

    def __init__(
        self,
        img_dir: Path,
        ann_file: Path,
        valid_category_ids: Tuple[int, ...] = (1, 2, 3),
        is_train: bool = False,
        use_occlusion_aug: bool = False,
        occ_prob: float = 0.35,
        occ_ratio_range: Tuple[float, float] = (0.10, 0.35),
        occ_modes: Sequence[str] = ("patch", "noise"),
        **kwargs,
    ) -> None:
        self.img_dir = Path(img_dir)
        self.ann_file = Path(ann_file)
        self.valid_category_ids = set(valid_category_ids)
        self.is_train = is_train
        self.use_occlusion_aug = bool(use_occlusion_aug and is_train)
        self.occ_prob = float(occ_prob)
        self.occ_ratio_range = occ_ratio_range
        self.occ_modes = tuple(occ_modes)
        self.transforms = build_transforms(is_train)

        if not self.ann_file.exists():
            raise FileNotFoundError(f"Arquivo de anotações não encontrado: {self.ann_file}")

        with open(self.ann_file, "r", encoding="utf-8") as f:
            coco = json.load(f)

        self.images: List[Dict[str, Any]] = coco.get("images", [])
        self.anns_by_img: Dict[int, List[Dict[str, Any]]] = {
            img["id"]: [] for img in self.images
        }

        for ann in coco.get("annotations", []):
            cat_id = int(ann["category_id"])
            if cat_id not in self.valid_category_ids:
                continue
            img_id = int(ann["image_id"])
            if img_id in self.anns_by_img:
                self.anns_by_img[img_id].append(ann)

    def __len__(self) -> int:
        return len(self.images)

    def __getitem__(self, idx: int) -> Tuple[torch.Tensor, Dict[str, torch.Tensor]]:
        img_info = self.images[idx]
        img_id = int(img_info["id"])
        img_path = self.img_dir / img_info["file_name"]

        image_np = np.array(Image.open(img_path).convert("RGB"))
        height, width = image_np.shape[:2]

        boxes: List[List[float]] = []
        labels: List[int] = []

        for ann in self.anns_by_img.get(img_id, []):
            x, y, w, h = ann["bbox"]
            x1 = max(0.0, float(x))
            y1 = max(0.0, float(y))
            x2 = min(float(width), float(x + w))
            y2 = min(float(height), float(y + h))
            if (x2 - x1) <= 1.0 or (y2 - y1) <= 1.0:
                continue
            boxes.append([x1, y1, x2, y2])
            labels.append(int(ann["category_id"]))

        transformed = self.transforms(
            image=image_np,
            bboxes=boxes,
            class_labels=labels,
        )
        image_aug = transformed["image"]
        boxes_aug = transformed["bboxes"]
        labels_aug = transformed["class_labels"]

        # Oclusão parcial sintética guiada pela bbox (somente se ativada no treino)
        if self.use_occlusion_aug and boxes_aug:
            image_aug, _ = apply_random_occlusion_aug(
                image_aug,
                boxes_aug,
                prob=self.occ_prob,
                ratio_range=self.occ_ratio_range,
                modes=self.occ_modes,
            )

        if boxes_aug:
            boxes_t = torch.tensor(boxes_aug, dtype=torch.float32)
            labels_t = torch.tensor(labels_aug, dtype=torch.int64)
            areas_t = (boxes_t[:, 2] - boxes_t[:, 0]) * (boxes_t[:, 3] - boxes_t[:, 1])
            iscrowd_t = torch.zeros((len(boxes_aug),), dtype=torch.int64)
        else:
            boxes_t = torch.zeros((0, 4), dtype=torch.float32)
            labels_t = torch.zeros((0,), dtype=torch.int64)
            areas_t = torch.zeros((0,), dtype=torch.float32)
            iscrowd_t = torch.zeros((0,), dtype=torch.int64)

        image_t = F.to_tensor(image_aug)
        target = {
            "boxes": boxes_t,
            "labels": labels_t,
            "image_id": torch.tensor([img_id], dtype=torch.int64),
            "area": areas_t,
            "iscrowd": iscrowd_t,
        }
        return image_t, target


def collate_fn(batch):
    return tuple(zip(*batch))
