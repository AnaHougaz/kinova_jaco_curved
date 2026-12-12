---
title: "Roteiro Lab"
---

# Roteiro de Bancada no Lab (Sem Tabuleiro)

> **Voltar:** [[Mapa|Mapa Geral]] | **Comandos:** [[open|Comandos (Open)]]

## 1. Checklist de Hoje no Lab

- [x] Medir a bancada e obstáculos com trena (anotar em **cm** nas tabelas abaixo).
- [ ] Conferir folga do cabo USB 3.0 da RealSense D435 nas juntas 4, 5 e 6 do Jaco (sem esticar ou enroscar).
- [ ] Subir o driver da RealSense D435 e verificar `/camera/color/image_raw` e profundidade alinhada (`640x480`).
- [ ] Subir o driver do Jaco real (`j2n6s300`) e verificar leitura das 6 juntas e nomes dos frames TF (`j2n6s300_link_base` e `j2n6s300_end_effector`).
- [ ] Escolher e medir **1 objeto rígido opaco** com auto-oclusão para o *Next-Best-View* (evitar vidro ou metal espelhado).
- [ ] *(Opcional, se houver impressora A4)* Imprimir tabuleiro `9x6` em escala 100% e colar numa placa rígida plana.

## 2. Como Medir sem Fazer Conta

Use o **centro da base fixa do Jaco** como ponto zero (`0 cm`) e anote tudo em **centímetros (cm)** direto da trena.

Depois, converteremos tudo para `lab_layout.yaml` (metros, centros geométricos e margens de segurança).

### Referencial de medição

- **Frente (+X):** direção principal para onde o braço trabalha na bancada.
- **Trás (-X):** direção atrás da base (parede / fundo da mesa).
- **Esquerda (+Y)** e **Direita (-Y):** olhando de trás da base para a frente da bancada.

## 3. Ficha de Medições (Anotar em cm)

### A. Mesa do Robô e Parede

| **O que medir com a trena** | **Medida (cm)** |
|---|---|
| Do centro da base até a **borda da frente** da mesa | `0,35` |
| Do centro da base até a **borda de trás** da mesa | `6,5` |
| Do centro da base até a **borda esquerda** da mesa | `4,75` |
| Do centro da base até a **borda direita** da mesa | `1,135` |
| **Espessura** do tampo da mesa | `0,4` |
| **Altura da base do Jaco** em relação ao tampo (0 se aparafusado diretamente no tampo) | `1` |
| Do centro da base até a **parede atrás** do robô | `6,5` |

### B. Impressora 3D (se estiver ao alcance do braço)

| **O que medir com a trena** | **Medida (cm)** |
|---|---|
| Em qual lado fica? (`esquerda` / `direita` / `frente` / `atrás`) | `direita` |
| Distância do centro da base até a **face mais próxima** (eixo frente/trás) | `5,4` |
| Distância do centro da base até a **face mais próxima** (eixo esquerda/direita) | `0,85` |
| **Largura** externa da impressora | `4,2` |
| **Profundidade** externa da impressora | `4,4` |
| **Altura** total a partir do tampo da mesa | `8,4` |

### C. Computador / Monitor (se estiver na bancada)

| **O que medir com a trena** | **Medida (cm)** |
|---|---|
| Em qual lado fica? (`esquerda` / `direita` / `frente` / `atrás`) | `frente` |
| Distância do centro da base até a **face mais próxima** (eixo frente/trás) | `5,4` |
| Distância do centro da base até a **face mais próxima** (eixo esquerda/direita) | `200` (`2 m`) |
| **Largura** externa do monitor/PC | `1,8` |
| **Profundidade** externa do monitor/PC | `4,2` |
| **Altura** total a partir do tampo da mesa | `3,7` |

### D. Objeto de Teste para o Next-Best-View (`jaco_active_viewpoint`)

| **O que anotar** | **Valor** |
|---|---|
| Nome / formato do objeto (ex.: caixa em L, peça 3D fosca) | `___` |
| **Largura × Profundidade × Altura** (cm) | `___ x ___ x ___` |
| Cor / acabamento (fosco, sem reflexo?) | `___` |