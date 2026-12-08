# Roteiro de Medição do Laboratório (UFBA)

Use este roteiro com trena métrica (ou trena a laser) para substituir todos os valores `# PROVISÓRIO - TODO_MEDIR` em `lab_layout.yaml`.

## 1. Sistema de Coordenadas

* **Origem `(0, 0, 0)`:** Centro geométrico da base do Kinova Jaco (`j2n6s300_link_base`), no plano superior do tampo da mesa (`z = 0`).
* **Eixo +X:** Para frente do robô (direção da área de trabalho/tabuleiro).
* **Eixo +Y:** Para a esquerda de quem olha no sentido +X.
* **Eixo +Z:** Vertical para cima.

## 2. Tabela de Medições a Preencher

| Item em `lab_layout.yaml` | O que medir | Valor medido (m) |
| :--- | :--- | :--- |
| `mesa_robo.dimensoes` | `[profundidade_X, largura_Y, espessura_Z]` | `TODO_MEDIR` |
| `mesa_robo.posicao` | Centro da mesa `[x, y, -espessura/2]` | `TODO_MEDIR` |
| `parede_fundo.posicao[0]` | Distância negativa da base até a face da parede (`-dist - 0.05`) | `TODO_MEDIR` |
| `impressora_3d.dimensoes` | `[dx, dy, dz]` (envelope externo com margem de +0.03 m) | `TODO_MEDIR` |
| `impressora_3d.posicao` | Centro geométrico `[x, y, dz/2]` | `TODO_MEDIR` |
| `computador_monitor.dimensoes` | `[dx, dy, dz]` (envelope externo com margem de +0.03 m) | `TODO_MEDIR` |
| `computador_monitor.posicao` | Centro geométrico `[x, y, dz/2]` | `TODO_MEDIR` |

## 3. Pós-medição

Após atualizar `lab_layout.yaml`, rode dentro do container:

```bash
python3 /root/catkin_ws/src/my_workspace/jaco_sim/scripts/gerar_cena.py
```
