# `core/` — Dataset Base, Treino, Explicabilidade, ONNX e OCR

Módulo principal de detecção de embalagens de medicamentos (`blister`, `caixa`, `frasco`) em **PyTorch** usando **Faster R-CNN + FPN**, preparado para integração com **NBV** (*Next-Best-View*) e leitura textual via **OCR**.

## Arquivos

| Arquivo | Função |
| :--- | :--- |
| `_path.py` | Adiciona `med_detector/` ao `sys.path` para importar `config.py` de qualquer diretório. |
| `dataset.py` | Carregamento COCO (`CocoMedicationDataset`) e pipeline de transformações **Albumentations**. |
| `build_base_alb_dataset.py` | Gera o dataset base `data/base_alb/` somando originais + cópias Albumentations, renomeando arquivos com as labels das bboxes (`idXXXX_<classes>_orig/albN.<ext>`). |
| `vis_albumentations.py` | Gera grades visuais em `assets/vis_albumentations/` para inspecionar transformações Albumentations e o recálculo das bboxes. |
| `model.py` | Fábrica de detectores (`fasterrcnn_resnet50_fpn_v2` / `fasterrcnn_mobilenet_v3_large_fpn`). |
| `train.py` | Loop de treinamento, validação (loss + mAP COCO), checkpoints e registro em `outputs/history.json`. |
| `plot_history.py` | Gera `assets/curvas_treino.png` a partir de `outputs/history.json`. |
| `infer_wbf_xai.py` | Inferência com **WBF** (*Weighted Boxes Fusion*) + TTA e mapas de explicabilidade **Eigen-CAM**. |
| `export_benchmark_onnx.py` | Exportação para **ONNX** (FP32 e INT8 dinâmico) com benchmark de latência em CPU. |
| `infer_ocr.py` | Recorte das ROIs detectadas, leitura com **PaddleOCR** (fallback **EasyOCR**) invariante a rotação e *fuzzy matching* (`rapidfuzz`). |

## Como Executar (a partir de `med_detector/`)

```bash
# 1. Construir dataset base (Originais + Albumentations) e inspecionar
python3 core/build_base_alb_dataset.py
python3 core/vis_albumentations.py

# 2. Treinar, plotar curvas, gerar WBF/Eigen-CAM e exportar ONNX
python3 core/train.py
python3 core/plot_history.py
python3 core/infer_wbf_xai.py
python3 core/export_benchmark_onnx.py

# 3. Inferência com OCR na embalagem detectada
python3 core/infer_ocr.py --image data/base_alb/test/<imagem>.jpg``` Todos os caminhos, hiperparâmetros e flags de aumento de dados ficam centralizados em ../config.py.
