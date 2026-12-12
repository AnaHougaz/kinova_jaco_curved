# Detector de Medicamentos (PyTorch + COCO)

Módulo de detecção de objetos desenvolvido em **PyTorch** para identificar embalagens de medicamentos na bancada do laboratório, contemplando três classes: **blister**, **caixa** e **frasco**.

Os pesos treinados serão integrados ao pipeline de **Percepção Ativa (NBV + OCR)**, utilizando o manipulador robótico **Kinova Jaco (`j2n6s300`)** e a câmera **Intel RealSense D435**.

---

## 1. Classes do Dataset

Anotações exportadas do **Roboflow** no formato **COCO**.

O índice `0` é reservado para `__background__` no Torchvision.

| ID | Classe | Descrição |
|:---:|:---|:---|
| `1` | `blister` | Cartelas de comprimidos |
| `2` | `caixa` | Caixas de medicamentos |
| `3` | `frasco` | Frascos e potes |

---

## 2. Estrutura do Módulo

```text
med_detector/
├── config.py          # Hiperparâmetros, caminhos, arquitetura e image_size
├── dataset.py         # Dataset COCO (Roboflow) + data augmentation
├── model.py           # Fábrica de detectores (Faster R-CNN / FCOS)
├── train.py           # Treinamento, validação (loss + mAP) e checkpoints
├── requirements.txt   # Dependências Python
├── README.md
├── assets/            # Gráficos e imagens de predições
├── data/              # Dataset local (ignorado no Git)
└── outputs/           # Checkpoints .pth e history.json (ignorado no Git)
```

---

## 3. Como Executar

### 3.1. Criar o ambiente virtual

```bash
cd med_detector

python3 -m venv .venv

source .venv/bin/activate
```

### 3.2. Instalar as dependências

```bash
pip install -r requirements.txt
```

### 3.3. Executar o treinamento

```bash
python3 train.py
```

---

## 4. Configuração do Experimento

| Parâmetro | Valor |
|:---|:---|
| **Arquitetura** | `fasterrcnn_resnet50_fpn_v2` |
| **Tamanho de entrada** | `(640, 800)` |
| **Otimizador** | `AdamW` |
| **Learning Rate** | `1e-4` |
| **Scheduler** | Cosine Annealing |
| **Épocas** | `40` |
| **Batch Size** | `4` |
| **Augmentations** | Horizontal Flip (`0.5`), Color Jitter (`0.4`) |
| **Split (train / val / test)** | `_preencher_` / `_preencher_` / `_preencher_` imagens |

---

## 5. Resultados Quantitativos

### 5.1. Métricas Gerais

**Melhor checkpoint:** Época `_XX_`

| Conjunto | Loss | mAP (0.50:0.95) | mAP@50 | mAP@75 |
|:---|---:|---:|---:|---:|
| **Validação** | `0.0000` | `0.0000` | `0.0000` | `0.0000` |
| **Teste** | — | `0.0000` | `0.0000` | `0.0000` |

### 5.2. Desempenho por Classe

**Conjunto de teste**

| Classe | AP@50 | Observações |
|:---|---:|:---|
| `blister` | `0.0000` | — |
| `caixa` | `0.0000` | — |
| `frasco` | `0.0000` | — |

---

## 6. Curvas de Treinamento

As curvas de treinamento devem ser geradas a partir dos dados registrados em `outputs/history.json`.

Salve o gráfico em:

```text
med_detector/assets/curvas_treino.png
```

Exemplo de visualização:

![Curvas de treinamento](assets/curvas_treino.png)

---

## 7. Exemplos Visuais — Conjunto de Teste

As imagens abaixo devem apresentar exemplos de inferência do modelo para cada classe.

Salve as predições no diretório `assets/`.

| Blister | Caixa | Frasco |
|:---:|:---:|:---:|
| ![Blister](data/images/train/blisterdefeito_png.rf.1kgx5At1Fpi1OrdbCZMz.png) | ![Caixa](data/images/train/Captura de tela 2025-05-18 190314_png.rf.bH6x78mDItbGcT5IG0Mp.png) | ![Frasco](data/images/train/WIN_20250623_15_31_46_Pro_jpg.rf.GoXO1OeXfvtKMsqA11Xw.jpg) |

---

## 8. Integração com o Pipeline de Percepção Ativa

O detector constitui uma das etapas do sistema de percepção robótica para identificação e localização de embalagens de medicamentos.

Fluxo previsto:

```text
Intel RealSense D435
         │
         ▼
  Aquisição de Imagens
         │
         ▼
   Detector de Objetos
      (PyTorch)
         │
         ▼
   Identificação das
       Embalagens
         │
         ▼
   Percepção Ativa (NBV)
         │
         ▼
       OCR
         │
         ▼
   Localização e
   Reconhecimento
         │
         ▼
   Kinova Jaco (j2n6s300)
         │
         ▼
       Preensão
```

O objetivo é utilizar a detecção de objetos como etapa inicial para orientar a seleção de novas perspectivas de câmera (*Next Best View — NBV*), reduzir oclusões e fornecer informações para as etapas posteriores de reconhecimento e preensão.

---

**Tecnologias:** Python · PyTorch · Torchvision · COCO · Roboflow · OpenCV · ROS