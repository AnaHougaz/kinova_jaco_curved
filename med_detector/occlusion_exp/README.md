# 1. Construção dos Datasets de Oclusão

A implementação parte do dataset COCO original, organizado nos conjuntos `train`, `val` e `test`, contendo os arquivos `_annotations.coco.json` e as classes válidas:

| ID | Classe |
|---|---|
| 1 | `blister` |
| 2 | `caixa` |
| 3 | `frasco` |

## 1.1. Geração de Oclusões por Porcentagem da Bounding Box

Para cada anotação COCO, representada por `[x, y, w, h]`, o código realiza a conversão para o formato `[x1, y1, x2, y2]`.

Em seguida, as coordenadas são limitadas às dimensões da imagem e utilizadas para calcular a região de oclusão.

A oclusão é aplicada em uma faixa correspondente a uma porcentagem da largura ou da altura da *bounding box*, posicionada em uma de suas quatro bordas:

- `left`: borda esquerda;
- `right`: borda direita;
- `top`: borda superior;
- `bottom`: borda inferior.

Dessa forma, é possível controlar a proporção da região ocluída em relação à dimensão da própria anotação.

## 1.2. Modos de Preenchimento da Região Ocluída

O gerador implementa quatro estratégias de preenchimento, permitindo simular diferentes condições de oclusão:

| Modo | Descrição |
|---|---|
| `patch` | Recorta uma região externa à *bounding box* da imagem original e a redimensiona para preencher a área ocluída, simulando a presença de outro objeto ou elemento do cenário. |
| `noise` | Preenche a região com ruído aleatório. |
| `mean` | Utiliza a cor média da imagem para preencher a região. |
| `black` | Preenche a região com pixels pretos. |

## 1.3. Construção e Organização dos Datasets

O script `build_occlusion_datasets.py` materializa os datasets modificados em diretórios separados por modo de preenchimento e nível de oclusão.

As porcentagens padrão são:

`0%`, `15%`, `30%`, `50%` e `70%`.

Esses valores podem ser modificados em `config.py`.

Cada dataset mantém a estrutura COCO original, preservando os conjuntos `train`, `val` e `test`, com suas respectivas imagens e anotações.

Além da geração individual por modo, o script oferece a opção `--mixed`, que permite combinar diferentes estratégias de preenchimento, conforme os modos definidos em `MIXED_OCCLUSION_MODES`, no arquivo `config.py`.

## 1.4. Aumento de Dados com Oclusão Durante o Treinamento

Além da geração de datasets em disco, existe uma implementação independente de aumento de dados (*data augmentation*) diretamente no pipeline de treinamento.

A classe `CocoMedicationDataset`, implementada em `dataset.py`, permite aplicar oclusões aleatórias por *bounding box* utilizando os seguintes parâmetros:

- `occ_prob`: probabilidade de aplicação da oclusão;
- `occ_ratio_range`: intervalo de porcentagens de oclusão;
- `occ_modes`: modos de preenchimento disponíveis;
- `is_train=True`: identifica o conjunto utilizado para treinamento;
- `use_occlusion_aug=True`: habilita o aumento de dados com oclusão.

Essa estratégia é aplicada exclusivamente durante o treinamento, em conjunto com as transformações do Albumentations.

---

# 2. Organização e Responsabilidades dos Arquivos Python

A implementação foi modularizada para separar configuração, geração de dados, processamento, treinamento, avaliação, visualização e inferência.

| Arquivo | Responsabilidade |
|---|---|
| `config.py` | Centraliza os caminhos dos datasets, hiperparâmetros e parâmetros de configuração dos experimentos de oclusão. Inclui `OCCLUSION_MODES`, `OCCLUSION_RATIOS`, `OCCLUSION_SIDE`, `MIXED_OCCLUSION_MODES`, `OCC_TRAIN_EPOCHS` e `OCC_CSV_PATH`. |
| `occlusion.py` | Implementa as funções de geração e aplicação de oclusões. Contém `occlude_bbox`, responsável pelo corte da região da *bounding box* e pelo preenchimento nos modos `patch`, `noise`, `mean` e `black`, e `apply_random_occlusion_aug`, utilizada no aumento de dados durante o treinamento. |
| `dataset.py` | Implementa o carregamento das anotações no formato COCO, o processamento das imagens e o pipeline de transformações com Albumentations. Também permite aplicar oclusões parciais aleatórias durante o treinamento, quando habilitadas. |
| `visualization.py` | Gera visualizações para inspeção dos dados antes do treinamento, armazenadas em `assets/vis_occlusion/`. Inclui grades comparativas por porcentagem de oclusão, comparação entre os quatro modos de preenchimento e prévias do dataset de treinamento. |
| `build_occlusion_datasets.py` | Gera e materializa os datasets COCO com diferentes níveis e modos de oclusão. Organiza os resultados nos conjuntos `train`, `val` e `test`, permitindo experimentos individuais ou combinações de modos por meio da opção `--mixed`. |
| `train_occlusion_exp.py` | Executa os experimentos de treinamento da Faster R-CNN utilizando os datasets de oclusão gerados. Realiza avaliações com as métricas `mAP@[0.50:0.95]`, `mAP@50`, `mAP@70` e `mAP@75`, salva os checkpoints e consolida os resultados em `occlusion_experiments.csv`. |
| `eval_occlusion.py` | Avalia a robustez de um checkpoint fixo (`best_model.pth`) diante de diferentes níveis de oclusão. Executa testes de estresse (*stress tests*) no conjunto `test` ou `val`, gerando arquivos JSON e gráficos para analisar a degradação do desempenho. |
| `plot_occlusion_csv.py` | Processa os resultados registrados em `occlusion_experiments.csv` e gera gráficos comparativos das métricas `mAP@50` e `mAP@70`, considerando os diferentes níveis de oclusão e estratégias de preenchimento. |
| `infer_ocr.py` | Implementa o pipeline de inferência combinando detecção de objetos e reconhecimento óptico de caracteres (OCR). A Faster R-CNN detecta os medicamentos, e cada *bounding box* é recortada com uma margem adicional para processamento pelo PaddleOCR, com fallback para EasyOCR e tratamento de rotações de `90°`, `180°` e `270°`. Por fim, utiliza *fuzzy matching*, por meio da biblioteca `rapidfuzz`, para comparar os textos reconhecidos com a lista de medicamentos cadastrados. |
