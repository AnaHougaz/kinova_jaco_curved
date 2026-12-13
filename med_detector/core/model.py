import _path  # noqa: F401
from typing import Tuple

import torchvision
from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
from torchvision.models.detection.fcos import FCOSHead


def build_model(
    model_name: str,
    num_classes: int,
    image_size: Tuple[int, int] = (640, 800),
    pretrained: bool = True,
    trainable_backbone_layers: int = 3,
):
    min_size, max_size = image_size

    if model_name == "fasterrcnn_resnet50_fpn_v2":
        weights = "DEFAULT" if pretrained else None
        model = torchvision.models.detection.fasterrcnn_resnet50_fpn_v2(
            weights=weights,
            trainable_backbone_layers=trainable_backbone_layers,
            min_size=min_size,
            max_size=max_size,
        )
        in_features = model.roi_heads.box_predictor.cls_score.in_features
        model.roi_heads.box_predictor = FastRCNNPredictor(in_features, num_classes)
        return model

    if model_name == "fasterrcnn_mobilenet_v3_large_fpn":
        weights = "DEFAULT" if pretrained else None
        model = torchvision.models.detection.fasterrcnn_mobilenet_v3_large_fpn(
            weights=weights,
            trainable_backbone_layers=trainable_backbone_layers,
            min_size=min_size,
            max_size=max_size,
        )
        in_features = model.roi_heads.box_predictor.cls_score.in_features
        model.roi_heads.box_predictor = FastRCNNPredictor(in_features, num_classes)
        return model

    if model_name == "fcos_resnet50_fpn":
        weights = "DEFAULT" if pretrained else None
        model = torchvision.models.detection.fcos_resnet50_fpn(
            weights=weights,
            trainable_backbone_layers=trainable_backbone_layers,
            min_size=min_size,
            max_size=max_size,
        )
        in_channels = model.backbone.out_channels
        num_anchors = model.head.classification_head.num_anchors
        model.head = FCOSHead(in_channels, num_anchors, num_classes)
        return model

    raise ValueError(f"MODEL_NAME desconhecido em config.py: '{model_name}'")