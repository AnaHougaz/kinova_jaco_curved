from pathlib import Path
from typing import Dict, Tuple

# ==============================================================================
# 1. CAMINHOS DO DATASET (ESTRUTURA COCO DO ROBOFLOW)
# ==============================================================================
BASE_DIR = Path(__file__).resolve().parent
DATA_ROOT = BASE_DIR / "data" / "images"

TRAIN_IMG_DIR = DATA_ROOT / "train"
VAL_IMG_DIR = DATA_ROOT / "val"
TEST_IMG_DIR = DATA_ROOT / "test"

# Ajuste o nome do .json caso tenha renomeado o arquivo exportado pelo Roboflow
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
# Opções suportadas em model.py:
#   - "fasterrcnn_resnet50_fpn_v2"       -> maior precisão (recomendado com GPU)
#   - "fasterrcnn_mobilenet_v3_large_fpn" -> mais leve/rápido (bom para notebook/CPU)
#   - "fcos_resnet50_fpn"                 -> detector anchor-free em estágio único
MODEL_NAME = "fasterrcnn_resnet50_fpn_v2"
PRETRAINED = True
TRAINABLE_BACKBONE_LAYERS = 3  # 0 a 5 (3 equilibra adaptação e risco de overfitting)

# Redimensionamento interno do detector (lado menor, lado maior)
IMAGE_SIZE: Tuple[int, int] = (640, 800)

# ==============================================================================
# 4. HIPERPARÂMETROS DE TREINAMENTO
# ==============================================================================
SEED = 42
DEVICE = "cuda"  # Faz fallback automático para "cpu" no train.py se CUDA não existir
USE_AMP = True   # Mixed precision (ativa apenas quando rodando em CUDA)

EPOCHS = 40
BATCH_SIZE = 2
NUM_WORKERS = 4

OPTIMIZER = "adamw"       # "adamw" ou "sgd"
LEARNING_RATE = 1e-4      # Para SGD, geralmente usa-se ~5e-3
WEIGHT_DECAY = 1e-4
MOMENTUM = 0.9            # Usado apenas se OPTIMIZER == "sgd"
GRAD_CLIP_NORM = 10.0

# Scheduler (reduz LR quando a métrica de validação estagnar)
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
EVAL_MAP_EVERY = 1        # Calcula mAP no conjunto val a cada N épocas
# =========================================================
# Experimentos de Oclusão Parcial (Train / Val / Test)
# =========================================================
OCCLUSION_DATASETS_ROOT = BASE_DIR / "data" / "occlusion_datasets"
OCCLUSION_MODES = ("patch", "noise", "mean", "black")
OCCLUSION_RATIOS = (0.0, 0.15, 0.30, 0.50, 0.70)   # 0% a 70%
OCCLUSION_SIDE = "random"                          # "random", "left", "right", "top", "bottom"

# Para misturar os tipos escolhidos depois de analisar o CSV:
MIXED_OCCLUSION_MODES = ("patch", "noise")

# Configurações rápidas para treino de comparação por oclusão (VRAM 3.68 GiB)
OCC_TRAIN_EPOCHS = 15
OCC_CSV_PATH = OUTPUT_DIR / "occlusion_experiments.csv"
