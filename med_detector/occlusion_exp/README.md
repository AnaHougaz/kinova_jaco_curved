# `occlusion_exp/` — Datasets e Experimentos de Oclusão Parcial Controlada

Módulo para gerar datasets sintéticos de oclusão ancorada em bordas (`left`, `right`, `top`, `bottom` ou `random`) sobre o dataset base (`data/base_alb/`), treinar modelos sob cada nível de oclusão (`0%` a `70%`) e avaliar a degradação de `mAP@50` e `mAP@70`.

## Estrutura de Datasets Gerados em `data/`

```text
data/
├── patch/
│   ├── 0pct/
│   ├── 15pct/
│   ├── 30pct/
│   ├── 50pct/
│   └── 70pct/
├── noise/
│   ├── 0pct/
│   ├── 15pct/
│   ├── 30pct/
│   ├── 50pct/
│   └── 70pct/
├── mean/
│   ├── 0pct/
│   ├── 15pct/
│   ├── 30pct/
│   ├── 50pct/
│   └── 70pct/
└── black/
    ├── 0pct/
    ├── 15pct/
    ├── 30pct/
    ├── 50pct/
    └── 70pct/

Cada diretório de porcentagem contém:
├── train/
├── val/
└── test/

Cada split contém as imagens e o arquivo
_annotations.coco.json.

Arquivos
Arquivo	Função
_path.py	Adiciona med_detector/ ao sys.path para importar config.py e core/.
occlusion.py	Implementa occlude_bbox (recorte exato por porcentagem da bbox em 4 modos: patch, noise, mean, black) e apply_random_occlusion_aug.
visualization.py	Gera prévias visuais em assets/vis_occlusion/ comparando níveis (0% a 70%) e modos de preenchimento.
build_occlusion_datasets.py	Lê data/base_alb/ e materializa data/<modo>/<pct>/{train,val,test} com _annotations.coco.json.
train_occlusion_exp.py	Treina e avalia o detector em cada dataset gerado, registrando mAP@[0.50:0.95], mAP@50, mAP@70 e mAP@75 em outputs/occlusion_experiments.csv.
eval_occlusion.py	Executa testes de estresse mantendo um checkpoint fixo e variando a porcentagem de oclusão no conjunto de teste ou validação.
plot_occlusion_csv.py	Lê outputs/occlusion_experiments.csv e gera gráficos comparativos de mAP@50 e mAP@70 em assets/.


