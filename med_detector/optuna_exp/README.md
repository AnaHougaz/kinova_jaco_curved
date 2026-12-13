# `optuna_exp/` — Otimização Bayesiana de Hiperparâmetros (Optuna + fANOVA)

Experimentos de busca de hiperparâmetros para a **Faster R-CNN** usando **Optuna** com amostrador **TPE** (*Tree-structured Parzen Estimator*), poda antecipada (**MedianPruner**) e objetivo **`mAP@[0.50:0.95]`**.

## Arquivos

| Arquivo | Função |
| :--- | :--- |
| `_path.py` | Adiciona `med_detector/` ao `sys.path` para importar `config.py` e `core/`. |
| `tune_optuna.py` | Executa os *trials* do Optuna, salva o estudo e registra os melhores hiperparâmetros encontrados. |
| `plot_optuna_paper.py` | Gera os gráficos acadêmicos em `assets/` (histórico TPE, curvas com pruning, importância **fANOVA** e dispersão de hiperparâmetros). |

## Como Executar (a partir de `med_detector/`)

```bash
# 1. Rodar a otimização de hiperparâmetros
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True python3 optuna_exp/tune_optuna.py

# 2. Gerar os gráficos para análise / artigo
python3 optuna_exp/plot_optuna_paper.py

Saídas Principais

    assets/optuna_paper_history.png

    assets/optuna_paper_pruning.png

    assets/optuna_paper_fanova.png

    assets/optuna_paper_hyperparams.png
    EOF
