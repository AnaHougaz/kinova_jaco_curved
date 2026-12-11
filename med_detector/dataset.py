import json
import random
from pathlib import Path
from typing import Any, Dict, List, Tuple

import torch
from PIL import Image
from torch.utils.data import Dataset
from torchvision.transforms import ColorJitter, functional as F


class CocoMedicationDataset(Dataset):
    """Dataset PyTorch para detecção de objetos no formato COCO (Roboflow)."""

    def __init__(
        self,
        img_dir: Path,
        ann_file: Path,
        valid_category_ids: Tuple[int, ...] = (1, 2, 3),
        is_train: bool = False,
        hflip_prob: float = 0.5,
        color_jitter_prob: float = 0.4,
    ) -> None:
        self.img_dir = Path(img_dir)
        self.ann_file = Path(ann_file)
        self.valid_category_ids = set(valid_category_ids)
        self.is_train = is_train
        self.hflip_prob = hflip_prob
        self.color_jitter_prob = color_jitter_prob
        self.color_jitter = ColorJitter(
            brightness=0.25, contrast=0.25, saturation=0.2, hue=0.03
        )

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
            # Ignora supercategoria id=0 ("objects") caso apareça em alguma anotação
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

        image = Image.open(img_path).convert("RGB")
        width, height = image.size

        boxes: List[List[float]] = []
        labels: List[int] = []
        areas: List[float] = []
        iscrowd: List[int] = []

        for ann in self.anns_by_img.get(img_id, []):
            x, y, w, h = ann["bbox"]
            x1 = max(0.0, float(x))
            y1 = max(0.0, float(y))
            x2 = min(float(width), float(x + w))
            y2 = min(float(height), float(y + h))

            # Descarta caixas degeneradas
            if (x2 - x1) <= 1.0 or (y2 - y1) <= 1.0:
                continue

            boxes.append([x1, y1, x2, y2])
            labels.append(int(ann["category_id"]))
            areas.append(float(ann.get("area", (x2 - x1) * (y2 - y1))))
            iscrowd.append(int(ann.get("iscrowd", 0)))

        if boxes:
            boxes_t = torch.tensor(boxes, dtype=torch.float32)
            labels_t = torch.tensor(labels, dtype=torch.int64)
            areas_t = torch.tensor(areas, dtype=torch.float32)
            iscrowd_t = torch.tensor(iscrowd, dtype=torch.int64)
        else:
            boxes_t = torch.zeros((0, 4), dtype=torch.float32)
            labels_t = torch.zeros((0,), dtype=torch.int64)
            areas_t = torch.zeros((0,), dtype=torch.float32)
            iscrowd_t = torch.zeros((0,), dtype=torch.int64)

        # Data augmentation apenas no treino
        if self.is_train:
            if random.random() < self.color_jitter_prob:
                image = self.color_jitter(image)

            if random.random() < self.hflip_prob:
                image = F.hflip(image)
                if boxes_t.numel() > 0:
                    old_x1 = boxes_t[:, 0].clone()
                    old_x2 = boxes_t[:, 2].clone()
                    boxes_t[:, 0] = width - old_x2
                    boxes_t[:, 2] = width - old_x1

        image_t = F.to_tensor(image)

        target = {
            "boxes": boxes_t,
            "labels": labels_t,
            "image_id": torch.tensor([img_id], dtype=torch.int64),
            "area": areas_t,
            "iscrowd": iscrowd_t,
        }
        return image_t, target


def collate_fn(batch: List[Tuple[torch.Tensor, Dict[str, torch.Tensor]]]):
    """Necessário para detectores Torchvision (listas de tensores com tamanhos variados)."""
    return tuple(zip(*batch))