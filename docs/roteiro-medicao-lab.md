---
title: "Roteiro Lab"
---

# Roteiro de Bancada no Lab (Sem Tabuleiro)

> **Voltar:** [[Mapa|Mapa Geral]] | **Comandos:** [[open|Comandos (Open)]]

## 1. Checklist de Hoje no Lab

- [ ] Medir a bancada e obstáculos com trena (anotar em **cm** nas tabelas abaixo).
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
| Do centro da base até a **borda da frente** da mesa | `___` |
| Do centro da base até a **borda de trás** da mesa | `___` |
| Do centro da base até a **borda esquerda** da mesa | `___` |
| Do centro da base até a **borda direita** da mesa | `___` |
| **Espessura** do tampo da mesa | `___` |
| **Altura da base do Jaco** em relação ao tampo (0 se aparafusado diretamente no tampo) | `___` |
| Do centro da base até a **parede atrás** do robô | `___` |

### B. Impressora 3D (se estiver ao alcance do braço)

| **O que medir com a trena** | **Medida (cm)** |
|---|---|
| Em qual lado fica? (`esquerda` / `direita` / `frente` / `atrás`) | `___` |
| Distância do centro da base até a **face mais próxima** (eixo frente/trás) | `___` |
| Distância do centro da base até a **face mais próxima** (eixo esquerda/direita) | `___` |
| **Largura** externa da impressora | `___` |
| **Profundidade** externa da impressora | `___` |
| **Altura** total a partir do tampo da mesa | `___` |

### C. Computador / Monitor (se estiver na bancada)

| **O que medir com a trena** | **Medida (cm)** |
|---|---|
| Em qual lado fica? (`esquerda` / `direita` / `frente` / `atrás`) | `___` |
| Distância do centro da base até a **face mais próxima** (eixo frente/trás) | `___` |
| Distância do centro da base até a **face mais próxima** (eixo esquerda/direita) | `___` |
| **Largura** externa do monitor/PC | `___` |
| **Profundidade** externa do monitor/PC | `___` |
| **Altura** total a partir do tampo da mesa | `___` |

### D. Objeto de Teste para o Next-Best-View (`jaco_active_viewpoint`)

| **O que anotar** | **Valor** |
|---|---|
| Nome / formato do objeto (ex.: caixa em L, peça 3D fosca) | `___` |
| **Largura × Profundidade × Altura** (cm) | `___ x ___ x ___` |
| Cor / acabamento (fosco, sem reflexo?) | `___` |

