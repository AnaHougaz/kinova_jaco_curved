from pathlib import Path
from typing import Dict, Optional, Tuple

# ==============================================================================
# 1. CAMINHOS DOS DATASETS (ESTRUTURA COCO JÁ GERADA)
# ==============================================================================
BASE_DIR = Path(__file__).resolve().parent
DATA_DIR = BASE_DIR / "data"
BASE_ALB_DIR = DATA_DIR / "base_alb"

# Dataset ativo para core/train.py e optuna_exp/tune_optuna.py:
#   - Base limpa (Albumentations offline): BASE_ALB_DIR
#   - Oclusão específica:                  DATA_DIR / "patch" / "30pct"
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
# 4. HIPERPARÂMETROS DE TREINAMENTO (OPTUNA)
# ==============================================================================
SEED = 42
DEVICE = "cuda"
USE_AMP = True

EPOCHS = 20
BATCH_SIZE = 2
NUM_WORKERS = 4

OPTIMIZER = "sgd"       # "adamw" ou "sgd"
LEARNING_RATE = 0.008960785365368127
WEIGHT_DECAY = 0.0006251373574521745
MOMENTUM = 0.9
GRAD_CLIP_NORM = 10.0

LR_SCHEDULER = "cosine"   # "cosine" ou "step"
LR_STEP_SIZE = 12
LR_GAMMA = 0.1
LR_MIN = 1e-6

# ==============================================================================
# 5. DATA AUGMENTATION ONLINE E AVALIAÇÃO
# ==============================================================================
# Como base_alb já possui Albumentations offline, ajuste para 0.0 se não quiser
# augmentation adicional durante o treino.
HFLIP_PROB = 0.5
COLOR_JITTER_PROB = 0.4
SCORE_THRESHOLD = 0.5
EVAL_MAP_EVERY = 1

# ==============================================================================
# 6. EXPERIMENTOS DE OCLUSÃO (occlusion_exp/)
# ==============================================================================
OCC_OUT_ROOT = DATA_DIR
OCC_MODES = ("patch", "noise", "mean", "black")
OCC_RATIOS = (0.0, 0.15, 0.30, 0.50, 0.70)
OCC_SIDE = "random"

# Aliases de compatibilidade para train_occlusion_exp.py / plot_occlusion_csv.py
OCCLUSION_DATASETS_ROOT = OCC_OUT_ROOT
OCCLUSION_MODES = OCC_MODES
OCCLUSION_RATIOS = OCC_RATIOS
OCCLUSION_SIDE = OCC_SIDE

MIXED_OCCLUSION_MODES = ("patch", "noise")
OCC_TRAIN_EPOCHS = 15
OCC_CSV_PATH = OUTPUT_DIR / "occlusion_experiments.csv"

# ==============================================================================
# 7. NOMEAÇÃO DE EXPERIMENTOS E CHECKPOINTS (.pth)
# ==============================================================================
# Deixe None para inferir automaticamente a partir de DATA_ROOT
# (ex.: base_alb, patch_30pct, noise_15pct).
EXPERIMENT_TAG: Optional[str] = None


def infer_experiment_tag(data_root: Path = DATA_ROOT) -> str:
    """Infere um rótulo legível (ex.: base_alb, patch_30pct) a partir de DATA_ROOT."""
    if EXPERIMENT_TAG:
        return EXPERIMENT_TAG.strip()

    root = Path(data_root).resolve()
    parts = [p.lower() for p in root.parts]

    for mode in ("patch", "noise", "mean", "black"):
        if mode in parts:
            idx = parts.index(mode)
            pct_part = parts[idx + 1] if idx + 1 < len(parts) else ""
            if pct_part.endswith("pct"):
                return f"{mode}_{pct_part}"
            return mode

    if "base_alb" in parts:
        return "base_alb"

    if root.name in ("train", "val", "test") and root.parent.name:
        return root.parent.name
    return root.name or "default"


def get_checkpoint_paths(tag: Optional[str] = None, data_root: Path = DATA_ROOT) -> dict:
    """Retorna caminhos exclusivos de pesos e histórico para o experimento."""
    exp_tag = tag or infer_experiment_tag(data_root)
    ckpt_dir = OUTPUT_DIR / "checkpoints" / exp_tag
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    return {
        "tag": exp_tag,
        "ckpt_dir": ckpt_dir,
        "best_weights": ckpt_dir / f"best_{exp_tag}.pth",
        "last_weights": ckpt_dir / f"last_{exp_tag}.pth",
        "history_json": ckpt_dir / f"history_{exp_tag}.json",
    }

# ==============================================================================
# 8. NEXT-BEST-VIEW (NBV) E NUVEM DE PONTOS RGB-D (KINOVA JACO)
# ==============================================================================
NBV_OUTPUT_DIR = OUTPUT_DIR / "nbv"
NBV_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

# Intrínsecos padrão da câmera RGB-D no punho (ex.: RealSense D435 em 640x480)
# Ajuste após calibração intrínseca da sua câmera
CAMERA_INTRINSICS = {
    "fx": 615.0,
    "fy": 615.0,
    "cx": 320.0,
    "cy": 240.0,
}

# Limiares de decisão NBV
NBV_MIN_DET_SCORE = 0.35          # Abaixo disso considera que não há objeto válido
NBV_DET_CONF_HIGH = 0.80          # Confiança alta de detecção (sem oclusão severa)
NBV_OCR_CONF_HIGH = 0.75          # Similaridade mínima do OCR/fuzzy matching para aprovar
NBV_UNCERTAINTY_THRESHOLD = 0.35  # Se incerteza total > 0.35, aciona NBV
NBV_MAX_STEPS = 4                 # Máximo de movimentos NBV antes de decidir

# Pesos da função de incerteza total U in [0, 1]
NBV_WEIGHTS = {
    "det": 0.35,   # Incerteza da detecção (score / oclusão parcial)
    "ocr": 0.35,   # Incerteza da leitura textual (rótulo virado / reflexo)
    "geom": 0.20,  # Penalidade por ângulo oblíquo em relação à normal da embalagem
    "box": 0.10,   # Variância espacial da bbox (WBF / TTA)
}

# Parâmetros geométricos para geração de vistas candidatas ao redor do alvo
NBV_STANDOFF_RADIUS_M = 0.35      # Distância da câmera até o centroide 3D (metros)
NBV_MIN_DEPTH_M = 0.10
NBV_MAX_DEPTH_M = 1.50

# ==============================================================================
# 9. CALIBRAÇÃO HAND-EYE (CÂMERA -> BASE_LINK KINOVA JACO)
# ==============================================================================
# Se existir um arquivo .npy ou .json com matriz 4x4, ele tem prioridade
HAND_EYE_CALIB_PATH = BASE_DIR / "outputs" / "nbv" / "T_base_cam.npy"

# Matriz extrínseca padrão 4x4 (T_base_cam: frame óptico da câmera -> base_link)
# Substitua pelos valores da calibração Hand-Eye do seu setup Kinova Jaco
HAND_EYE_T_BASE_CAM = [
    [0.0, -1.0,  0.0, 0.42],
    [-1.0, 0.0,  0.0, 0.00],
    [0.0,  0.0, -1.0, 0.55],
    [0.0,  0.0,  0.0, 1.00],
]

# Limites físicos de segurança no frame base_link do Kinova Jaco (metros)
NBV_WORKSPACE_BOUNDS_BASE = {
    "z_min": 0.04,       # Altura mínima acima do tampo da mesa
    "z_max": 0.85,       # Altura máxima de trabalho
    "r_xy_min": 0.18,    # Raio mínimo (evita colisão com a própria base)
    "r_xy_max": 0.72,    # Alcance máximo radial do braço Jaco
}

# ==============================================================================
# 9. CALIBRAÇÃO HAND-EYE (CÂMERA -> BASE_LINK KINOVA JACO)
# ==============================================================================
# Se existir um arquivo .npy ou .json com matriz 4x4, ele tem prioridade
HAND_EYE_CALIB_PATH = BASE_DIR / "outputs" / "nbv" / "T_base_cam.npy"

# Matriz extrínseca padrão 4x4 (T_base_cam: frame óptico da câmera -> base_link)
# Substitua pelos valores da calibração Hand-Eye do seu setup Kinova Jaco
HAND_EYE_T_BASE_CAM = [
    [0.0, -1.0,  0.0, 0.42],
    [-1.0, 0.0,  0.0, 0.00],
    [0.0,  0.0, -1.0, 0.55],
    [0.0,  0.0,  0.0, 1.00],
]

# Limites físicos de segurança no frame base_link do Kinova Jaco (metros)
NBV_WORKSPACE_BOUNDS_BASE = {
    "z_min": 0.04,       # Altura mínima acima do tampo da mesa
    "z_max": 0.85,       # Altura máxima de trabalho
    "r_xy_min": 0.18,    # Raio mínimo (evita colisão com a própria base)
    "r_xy_max": 0.72,    # Alcance máximo radial do braço Jaco
}

# ==============================================================================
# 9. CALIBRAÇÃO HAND-EYE (CÂMERA -> BASE_LINK KINOVA JACO)
# ==============================================================================
# Se existir um arquivo .npy ou .json com matriz 4x4, ele tem prioridade
HAND_EYE_CALIB_PATH = BASE_DIR / "outputs" / "nbv" / "T_base_cam.npy"

# Matriz extrínseca padrão 4x4 (T_base_cam: frame óptico da câmera -> base_link)
# Substitua pelos valores da calibração Hand-Eye do seu setup Kinova Jaco
HAND_EYE_T_BASE_CAM = [
    [0.0, -1.0,  0.0, 0.42],
    [-1.0, 0.0,  0.0, 0.00],
    [0.0,  0.0, -1.0, 0.55],
    [0.0,  0.0,  0.0, 1.00],
]

# Limites físicos de segurança no frame base_link do Kinova Jaco (metros)
NBV_WORKSPACE_BOUNDS_BASE = {
    "z_min": 0.04,       # Altura mínima acima do tampo da mesa
    "z_max": 0.85,       # Altura máxima de trabalho
    "r_xy_min": 0.18,    # Raio mínimo (evita colisão com a própria base)
    "r_xy_max": 0.72,    # Alcance máximo radial do braço Jaco
}

# ==============================================================================
# 9. CALIBRAÇÃO HAND-EYE (CÂMERA -> BASE_LINK KINOVA JACO)
# ==============================================================================
# Se existir um arquivo .npy ou .json com matriz 4x4, ele tem prioridade
HAND_EYE_CALIB_PATH = BASE_DIR / "outputs" / "nbv" / "T_base_cam.npy"

# Matriz extrínseca padrão 4x4 (T_base_cam: frame óptico da câmera -> base_link)
# Substitua pelos valores da calibração Hand-Eye do seu setup Kinova Jaco
HAND_EYE_T_BASE_CAM = [
    [0.0, -1.0,  0.0, 0.42],
    [-1.0, 0.0,  0.0, 0.00],
    [0.0,  0.0, -1.0, 0.55],
    [0.0,  0.0,  0.0, 1.00],
]

# Limites físicos de segurança no frame base_link do Kinova Jaco (metros)
NBV_WORKSPACE_BOUNDS_BASE = {
    "z_min": 0.04,       # Altura mínima acima do tampo da mesa
    "z_max": 0.85,       # Altura máxima de trabalho
    "r_xy_min": 0.18,    # Raio mínimo (evita colisão com a própria base)
    "r_xy_max": 0.72,    # Alcance máximo radial do braço Jaco
}
