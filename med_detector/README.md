# `med_detector` — Detecção de Embalagens de Medicamentos (PyTorch + NBV + OCR)

Módulo de percepção visual para o sistema de verificação automatizada de medicamentos com manipulador **Kinova Jaco** e câmera RGB-D **Intel RealSense D435**.

A arquitetura separa deliberadamente a **detecção geométrica da embalagem** (`blister`, `caixa`, `frasco`) da **leitura textual via OCR genérico** (*PaddleOCR / EasyOCR + Fuzzy Matching*). Dessa forma, o detector localiza medicamentos mesmo quando a face legível está oculta, acionando o planejador **Next-Best-View (NBV)** em malha fechada até que o nome seja confirmado.

---

## 1. Metodologia

1. **Base de Dados e Estratificação (`resplit_coco.py`):**
   * Formato **MS COCO** com 167 imagens e 279 instâncias anotadas em 3 classes (`blister`, `caixa`, `frasco`).
   * Re-divisão estratificada multilabel **70% treino / 15% validação / 15% teste** agrupada por nome original para eliminar vazamento de dados (*data leakage*) e garantir representatividade da classe minoritária (`frasco`).
2. **Arquitetura (`model.py`):**
   * **Faster R-CNN + FPN** (`fasterrcnn_resnet50_fpn_v2` / `fasterrcnn_mobilenet_v3_large_fpn`), escolhida por preservar resolução multiescala para objetos pequenos (`blister`, `frasco`) coexistindo com embalagens maiores (`caixa`) na bancada.
3. **Aumento de Dados Realista (`dataset.py`):**
   * Pipeline **Albumentations** simulando reflexo especular, variação de iluminação, desfoque de movimento do manipulador, perspectiva e ruído de sensor.
4. **Otimização Bayesiana de Hiperparâmetros (`tune_optuna.py`):**
   * **Optuna** com amostrador **TPE** (*Tree-structured Parzen Estimator*), poda antecipada (**MedianPruner**) e objetivo **`mAP@[0.50:0.95]`**, acompanhado de análise de importância **fANOVA**.
5. **Pós-processamento, Explicabilidade e Deploy (`infer_wbf_xai.py`, `export_benchmark_onnx.py`):**
   * **WBF** (*Weighted Boxes Fusion*) com *Test-Time Augmentation* para caixas mais estáveis antes da projeção 3D.
   * **Eigen-CAM** nas ativações do backbone para validação visual de explicabilidade (XAI).
   * Exportação **ONNX (FP32 e INT8 dinâmico)** com benchmark de latência em CPU para integração ROS.
6. **Avaliação de Oclusão Parcial Controlada (`occlusion.py`, `build_occlusion_datasets.py`, `train_occlusion_exp.py`):**
   * Oclusão ancorada em bordas (`left`, `right`, `top`, `bottom`) cobrindo frações exatas (`0%` a `70%`) da área da `bbox` em 4 modos (`patch`, `noise`, `mean`, `black`), permitindo avaliação isolada por tipo e posterior combinação.

---

## 2. Otimização de Hiperparâmetros (Optuna + fANOVA)

| Histórico de Otimização (TPE) | Curvas por Época e Pruning |
| :---: | :---: |
| ![Histórico Optuna](assets/optuna_paper_history.png) | ![Pruning Optuna](assets/optuna_paper_pruning.png) |

| Importância dos Hiperparâmetros (fANOVA) | Dispersão por Hiperparâmetro |
| :---: | :---: |
| ![Importância fANOVA](assets/optuna_paper_fanova.png) | ![Dispersão Hiperparâmetros](assets/optuna_paper_hyperparams.png) |

---

## 3. Resultados de Treinamento, WBF e Explicabilidade (Eigen-CAM)

![Curvas de Treinamento](assets/curvas_treino.png)

### Predições com WBF (esquerda) e Mapa de Ativação Eigen-CAM (direita)

| Amostra 1 | Amostra 2 |
| :---: | :---: |
| ![WBF e Eigen-CAM 1](assets/pred_wbf_xai_1.png) | ![WBF e Eigen-CAM 2](assets/pred_wbf_xai_2.png) |

### Métricas Consolidadas (preencher a partir de `outputs/history.json` e `outputs/benchmark_latency.json`)

| Split / Formato | `mAP@[0.50:0.95]` | `mAP@50` | `mAP@75` | Latência CPU (ms) | Tamanho (MB) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **PyTorch FP32 (Teste)** | `—` | `—` | `—` | `—` | `—` |
| **ONNX FP32** | `—` | `—` | `—` | `—` | `—` |
| **ONNX INT8 (Dinâmico)** | `—` | `—` | `—` | `—` | `—` |

---

## 4. Estudo de Oclusão Parcial (0% a 70% em 4 Modos)

### Inspeção Visual dos Tipos de Preenchimento (`patch`, `noise`, `mean`, `black`)

![Comparativo de Modos de Oclusão](assets/vis_occlusion/modes_compare_35pct.png)

### Comparativo `mAP@50` e `mAP@70` por Tipo de Oclusão (`outputs/occlusion_experiments.csv`)

![Comparativo de Oclusão mAP50 e mAP70](assets/occlusion_comparison_map50_map70.png)

---

## 5. Como Reproduzir

```bash
# 1. Otimização de hiperparâmetros e gráficos acadêmicos
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True python3 tune_optuna.py
python3 plot_optuna_paper.py

# 2. Treino principal, curvas, WBF/Eigen-CAM e benchmark ONNX
python3 train.py && python3 plot_history.py && python3 infer_wbf_xai.py && python3 export_benchmark_onnx.py

# 3. Gerar datasets separados para os 4 tipos de oclusão (0% a 70%)
python3 build_occlusion_datasets.py

# 4. Treinar nos datasets separados, salvar CSV e plotar mAP@50 e mAP@70
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True python3 train_occlusion_exp.py
python3 plot_occlusion_csv.py

# 5. Depois de escolher os melhores tipos em config.py (MIXED_OCCLUSION_MODES):
python3 build_occlusion_datasets.py --mixed
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True python3 train_occlusion_exp.py --mixed
python3 plot_occlusion_csv.py

# 6. Inferência com OCR genérico (PaddleOCR com fallback para EasyOCR)
python3 infer_ocr.py --image data/images/test/<sua_imagem>.jpg
``` 