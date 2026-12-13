from pathlib import Path
from typing import Dict, Tuple

# ==============================================================================
# 1. CAMINHOS DO DATASET (ESTRUTURA COCO)
# ==============================================================================
BASE_DIR = Path(__file__).resolve().parent

# Dataset base (Originais + Albumentations, renomeado)
BASE_ALB_DIR = BASE_DIR / "data" / "base_alb"

# Troque para o caminho do dataset original se ainda for rodar build_base_alb_dataset.py
# Depois de gerado o base_alb, mantenha DATA_ROOT = BASE_ALB_DIR
DATA_ROOT = BASE_ALB_DIR

TRAIN_IMG_DIR = DATA_ROOT / "train"
VAL_IMG_DIR = DATA_ROOT / "val"
TEST_IMG_DIR = DATA_ROOT / "test"

TRAIN_ANN_FILE = TRAIN_IMG_DIR / "_annotations.coco.json"
VAL_ANN_FILE = VAL_IMG_DIR / "_annotations.coco.json"
TEST_ANN_FILE = TEST_IMG_DIR / "_annotations.coco.json"

OUTPUT_DIR = BASE_DIR / "outputs"
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

# ==============================================================================
# 2. CLASSES (0 = background no Torchvision; 1..3 = IDs do seu COCO)
# ==============================================================================
CLASS_NAMES: Dict[int, str] = {
    0: "__background__",
    1: "blister",
    2: "caixa",
    3: "frasco",
}
NUM_CLASSES = len(CLASS_NAMES)  # 4 (background + 3 classes)

# ==============================================================================
# 3. ARQUITETURA E TAMANHO DE ENTRADA
# ==============================================================================
MODEL_NAME = "fasterrcnn_resnet50_fpn_v2"
PRETRAINED = True
TRAINABLE_BACKBONE_LAYERS = 3
IMAGE_SIZE: Tuple[int, int] = (640, 800)

# ==============================================================================
# 4. HIPERPARÂMETROS DE TREINAMENTO
# ==============================================================================
SEED = 42
DEVICE = "cuda"
USE_AMP = True

EPOCHS = 40
BATCH_SIZE = 2
NUM_WORKERS = 4

OPTIMIZER = "adamw"       # "adamw" ou "sgd"
LEARNING_RATE = 1e-4
WEIGHT_DECAY = 1e-4
MOMENTUM = 0.9
GRAD_CLIP_NORM = 10.0

LR_SCHEDULER = "cosine"   # "cosine" ou "step"
LR_STEP_SIZE = 12
LR_GAMMA = 0.1
LR_MIN = 1e-6

# ==============================================================================
# 5. DATA AUGMENTATION E AVALIAÇÃO
# ==============================================================================
HFLIP_PROB = 0.5
COLOR_JITTER_PROB = 0.4
SCORE_THRESHOLD = 0.5
EVAL_MAP_EVERY = 1

# ==============================================================================
# 6. DATASET BASE (ALBUMENTATIONS OFFLINE) E OCLUSÕES EM data/
# ==============================================================================
ALB_COPIES_PER_IMAGE = 2           # Cópias Albumentations por imagem no train
ALB_APPLY_SPLITS = ("train",)      # Em val/test mantém apenas originais renomeadas

OCC_OUT_ROOT = BASE_DIR / "data"   # Cria data/patch, data/noise, data/mean, data/black
OCC_MODES = ("patch", "noise", "mean", "black")
OCC_RATIOS = (0.0, 0.15, 0.30, 0.50, 0.70)
OCC_SIDE = "random"                # "random", "left", "right", "top", "bottom"

# Aliases de compatibilidade para train_occlusion_exp.py / plot_occlusion_csv.py
OCCLUSION_DATASETS_ROOT = OCC_OUT_ROOT
OCCLUSION_MODES = OCC_MODES
OCCLUSION_RATIOS = OCC_RATIOS
OCCLUSION_SIDE = OCC_SIDE

MIXED_OCCLUSION_MODES = ("patch", "noise")
OCC_TRAIN_EPOCHS = 15
OCC_CSV_PATH = OUTPUT_DIR / "occlusion_experiments.csv"

# ==============================================================================
# 7. EXPANSÃO OFFLINE COMBINADA (build_augmented_dataset.py)
# ==============================================================================
AUG_DATASETS_ROOT = BASE_DIR / "data" / "augmented_datasets"
AUG_DATASET_NAME = "med_expanded_patch30_alb"

AUG_KEEP_ORIGINAL = True
AUG_ADD_ALB_ONLY = True
AUG_ADD_OCC_ONLY = True
AUG_ADD_ALB_AND_OCC = True

AUG_COPIES_PER_IMAGE = 1
AUG_OCC_MODE = "patch"
AUG_OCC_RATIO = 0.30
AUG_OCC_SIDE = "random"
AUG_APPLY_SPLITS = ("train",)