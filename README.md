# Kinova Jaco Gen2 (`j2n6s300`): Cinemática, Calibração Eye-in-Hand, Percepção Ativa e Manipulação

> 🌿 **Branch atual: `feat/nbv-pipeline`**
>
> Integração do manipulador **Kinova Jaco Gen2** com punho curvo (`j2n6s300`, 6 DoF, garra de 3 dedos) e câmera RGB-D **Intel RealSense D435** em configuração *eye-in-hand*. O repositório cobre:
> * validação cinemática (FK/IK);
> * calibração extrínseca ($AX = XB$);
> * um pipeline completo de **percepção ativa com manipulação**. O robô procura uma caixa de medicamento na bancada, lê o nome no rótulo (OCR) e, quando o rótulo não está legível, escolhe sozinho de onde olhar (*Next-Best-View*, NBV). Só depois de identificar o medicamento ele pega a caixa, leva até um destino e volta à posição inicial.

> 📷 **[FOTO 1: visão geral]** Cena do Gazebo com o Jaco, a câmera no punho e a caixa de medicamento na bancada.
> Salve como `docs/images/pipeline/01_visao_geral.png` e descomente a linha abaixo.
<!-- ![Visão geral da cena](docs/images/pipeline/01_visao_geral.png) -->

---

## Sumário

1. [Resultados consolidados](#-resultados-consolidados)
2. [Calibração eye-in-hand](#-calibração-eye-in-hand-j2n6s300--realsense-d435)
3. [Pipeline de percepção ativa e manipulação](#-pipeline-de-percepção-ativa-e-manipulação)
   * [Visão geral e notação](#31-visão-geral-e-notação)
   * [Etapa 0: Home com manipulabilidade](#32-etapa-0-postura-home-pela-manipulabilidade)
   * [Etapa 1: busca em grade, detecção e projeção 3D](#33-etapa-1-busca-em-grade-detecção-e-projeção-3d)
   * [Etapa 2: travamento do olhar (gaze lock)](#34-etapa-2-travamento-do-olhar-gaze-lock)
   * [Etapa 3: aproximação com olhar travado e OCR](#35-etapa-3-aproximação-com-olhar-travado-e-ocr)
   * [Etapa 3.5: Next-Best-View (NBV)](#36-etapa-35-next-best-view-nbv)
   * [Etapa 4: pega e elevação](#37-etapa-4-pega-e-elevação)
   * [Etapas 5 e 6: colocação e retorno](#38-etapas-5-e-6-colocação-e-retorno)
   * [Loop de episódios e métricas](#39-loop-de-episódios-e-métricas)
   * [Decisões de infraestrutura](#310-decisões-de-infraestrutura-e-o-porquê)
4. [Como rodar](#-como-rodar)
5. [Limitações e próximos passos](#-limitações-conhecidas-e-próximos-passos)
6. [Estrutura do repositório](#-estrutura-do-repositório)

---

## 📊 Resultados Consolidados

### Cinemática e calibração

| Etapa | Ambiente | Modelo | Métrica Principal | Resultado | Código / Config |
|---|---|---|---|---|---|
| **Cinemática Direta (FK)** | Hardware Real | `j2n6s300` | Erro de Posição / Orientação | **0,076 mm** / **0,0000°** | [fk_dh_vs_tf.py](tests/fk/fk_dh_vs_tf.py) |
| **Cinemática Inversa (IK)** | Hardware Real | `j2n6s300` | Erro em Laço Fechado | **0,076 mm** | [ik_real_test.py](tests/ik/ik_real_test.py) |
| **FK / IK (Simulação)** | Gazebo | `j2n6s300` | Erro de Posição / Orientação | **0,070 mm** / **0,0009°** | [jaco_sim/](jaco_sim/) |
| **Calibração Eye-in-Hand** | Gazebo + D435 | `j2n6s300` | Erro de Translação / Rotação | **3,69 mm** / **< 0,3°** | [handeye.yaml](jaco_perception/config/handeye.yaml) |
| **Consistência Espacial** | Gazebo + D435 | `j2n6s300` | Desvio do Alvo na Base (`X, Y, Z`) | **[1,3; 1,9; 0,4] mm** | [calibrar_handeye.py](jaco_perception/scripts/calibrar_handeye.py) |

### Percepção ativa e manipulação (Gazebo, resultados preliminares)

> ⚠️ Estes números vêm de **episódios individuais** usados durante o desenvolvimento. Ainda não são uma estatística. A avaliação com N episódios por condição está descrita em [Loop de episódios](#39-loop-de-episódios-e-métricas).

| Teste | Cenário | Resultado |
|---|---|---|
| Pega isolada (pose real da caixa, `--grasp-only`) | `cima` | Caixa real subiu **+18,5 cm** (2/2) |
| Pega → colocação → retorno (`--grasp-only`) | `cima` | Colocada a **1,5 cm** do destino, inclinação 0°, Home OK |
| Pipeline completo (percepção → pega) | `cima` | Erro da percepção **1,8 cm**; OCR 0,57 → **0,82** após a aproximação; caixa subiu +18,4 cm |
| Pipeline completo com NBV | `lado` | OCR **0,00 → 0,86** com **1** vista do NBV; erro do eixo de pinça **4°** |
| Loop de 5 episódios (v1) | `lado` | detecção **5/5** · OCR confirmado **3/5** · pega **1/5** · colocação **0/5** (3,8 cm > 3 cm) · Home **5/5** · erro médio da percepção **2,5 cm** · ~212 s/episódio |

**O que o loop v1 mostrou, e o que foi mudado em seguida** (a revalidação está pendente):
* **Viés do centro da caixa:** o centróide da ROI ficou ~2,5 cm deslocado para o lado da câmera em 5 de 5 episódios, porque é puxado pela face lateral visível. Numa caixa de 6 cm isso faz os dedos fecharem ao lado. → A pega passou a usar o centro do retângulo da tampa (Seção 3.7a).
* **Orientação da garra:** com yaw em passos de 30°, a melhor orientação podia ficar ~25° torta, e um dedo caía sobre a tampa (caixa empurrada 7 cm e girada 30°). → Yaw em passos de 5°, exigindo primeiro um alinhamento de até 12°.
* **Distância do OCR:** vistas a 0,36–0,42 m leram 0,90 (4/4) e a 0,48 m leram 0,00 (2/2). → O prior de distância foi ajustado para $d_{	ext{opt}}=0{,}40$, $s_d=0{,}06$.
* **Segurança:** num episódio, uma leitura fraca (0,38) produziu um nome errado e a pega seguiu mesmo assim. → Agora o robô **só pega com o rótulo confirmado** (padrão; `--no-require-ocr` desliga) e o registro só guarda o medicamento quando confirmado.

> 📷 **[FOTO 2: gráfico de resultados do loop]** Taxas de sucesso por etapa geradas a partir de `outputs/nbv/gazebo_nbv_episodios.json`.
<!-- ![Resultados do loop](docs/images/pipeline/02_resultados_loop.png) -->

---

## 🎯 Calibração Eye-in-Hand (`j2n6s300` + RealSense D435)

Para projetar nuvens de pontos 3D e poses de preensão diretamente no referencial da base do robô (`j2n6s300_link_base`), foi realizada a calibração extrínseca **Eye-in-Hand** ($AX = XB$), estimando a transformação rígida $T_{\text{ee}}^{\text{cam}}$ entre o punho (`j2n6s300_end_effector`) e o sensor óptico da câmera.

### Metodologia e Configuração Experimental

* **Sensor e Resolução:** Intel RealSense D435 acoplada ao punho do Kinova Jaco 2 (`j2n6s300`), operando em `640×480`.
* **Alvo de Calibração:** Tabuleiro de xadrez planar com padrão `9×6` cantos internos (**54 pontos de controle**) e quadrados de `30 mm`, posicionado sobre a bancada em `[0.250, -0.150, 0.0025] m`.
* **Amostragem com Paralaxe:** Coleta automatizada ([coleta_poses_calibracao.py](jaco_perception/scripts/coleta_poses_calibracao.py)) de **10 poses** distintas com variação de altura (`0,41 m` a `0,55 m`), inclinação e deslocamento *off-center* em relação ao alvo para evitar degenerescências de rotação.
* **Sincronização de Quadros:** Assinatura contínua no tópico `/camera/color/image_raw` aguardando novos quadros após a estabilização das juntas para evitar defasagem entre a leitura cinemática ($T_{\text{base}}^{\text{ee}}$ via `tf2`) e a estimativa visual ($T_{\text{cam}}^{\text{alvo}}$ via `cv2.solvePnP` com `SOLVEPNP_IPPE` e refinamento subpixel `cornerSubPix`).

![Detecção dos 54 cantos internos e eixos 3D PnP](docs/images/tabuleiro_calibracao.png)

### Comparativo de Solvers ($AX = XB$)

Os cinco algoritmos clássicos do `cv2.calibrateHandEye` foram avaliados sobre as 10 amostras frente ao gabarito geométrico definido no URDF (`t = [0.0706, 0.0175, -0.0675] m`, `RPY = [0.0°, 0.0°, 0.0°]`):

| Algoritmo | Translação `[x, y, z]` (m) | Erro de Translação | Rotação `RPY` (graus) |
| :--- | :---: | :---: | :---: |
| **ANDREFF (Selecionado)** | **`[0.0737, 0.0171, -0.0656]`** | **`3,69 mm`** | **`[-0.27, 0.13, -0.06]`** |
| TSAI | `[0.0650, 0.0171, -0.0657]` | `5,92 mm` | `[-0.28, 0.13, -0.05]` |
| PARK | `[0.0650, 0.0170, -0.0657]` | `5,92 mm` | `[-0.32, 0.13, -0.05]` |
| HORAUD | `[0.0650, 0.0171, -0.0657]` | `5,92 mm` | `[-0.28, 0.13, -0.05]` |
| DANIILIDIS | `[0.0639, 0.0172, -0.0655]` | `7,00 mm` | `[-0.26, 0.13, -0.06]` |

### Resultados e Validação Espacial

* **Precisão Extrínseca:** O solver **ANDREFF** atingiu erro euclidiano de translação de **3,69 mm** (desvio de `3,1 mm` em X, `0,4 mm` em Y e `1,9 mm` em Z) e erro angular máximo de **0,27°**, dentro da faixa de ruído nativo de profundidade da RealSense D435 na distância de trabalho (`~0,45 m`).
* **Consistência na Base do Robô:** Ao reprojetar a pose do tabuleiro de todas as 10 amostras para o referencial `j2n6s300_link_base` usando a matriz calibrada ([handeye.yaml](jaco_perception/config/handeye.yaml)), obteve-se a posição média **`[0.2503, -0.1497, -0.0002] m`** com desvio padrão de **`[1,3 mm, 1,9 mm, 0,4 mm]`**.

---

## 🧠 Pipeline de Percepção Ativa e Manipulação

Código principal: [`med_detector/core/gazebo_nbv_node.py`](med_detector/core/gazebo_nbv_node.py) (nó ROS) e [`med_detector/core/nbv_melhorias.py`](med_detector/core/nbv_melhorias.py) (manipulabilidade, candidatos e pontuação do NBV).

### 3.1 Visão geral e notação

O robô executa um **episódio** com as etapas abaixo. Cada etapa só começa se a anterior deu certo, e cada uma registra seu resultado.

```mermaid
flowchart LR
    E0["0 · Home<br/>(máx. manipulabilidade)"] --> E1["1 · Busca em grade<br/>Faster R-CNN + filtro de 3 quadros"]
    E1 --> E2["2 · Gaze lock<br/>câmera aponta para o alvo"]
    E2 --> E3["3 · Aproximação<br/>com olhar travado + OCR"]
    E3 -->|"conf OCR ≥ 0,65"| E4["4 · Pega e elevação"]
    E3 -->|"conf OCR < 0,65"| E35["3.5 · NBV<br/>escolhe a próxima vista"]
    E35 -->|"leu o rótulo ou<br/>esgotou as vistas"| E4
    E4 --> E5["5 · Transporte<br/>e colocação"]
    E5 --> E6["6 · Retorno ao Home"]
```

**Notação.**
* **Transformações:** $T_{a}^{b} \in SE(3)$ é a pose do frame $b$ escrita no frame $a$. Todo o raciocínio geométrico é feito no frame da base, `j2n6s300_link_base`. A câmera é localizada pela cadeia
  $$T_{\text{base}}^{\text{cam}} = T_{\text{base}}^{\text{ee}}(q)\; T_{\text{ee}}^{\text{cam}},$$
  em que $T_{\text{base}}^{\text{ee}}(q)$ vem da cinemática direta (TF) e $T_{\text{ee}}^{\text{cam}}$ da calibração eye-in-hand. No log aparece `t=[0.075, -0.033, -0.153]`.
* **Configuração do braço:** $q \in \mathbb{R}^6$ são as juntas do braço. $J(q) \in \mathbb{R}^{6\times 6}$ é a Jacobiana geométrica.
* **Alvo:** $\mathbf{p}$ é o centróide estimado da caixa e $\hat{\mathbf{n}}$ é a normal estimada da face visível.

**Cenários de teste** ([`jaco_sim/scripts/sync_gazebo_lab.py`](jaco_sim/scripts/sync_gazebo_lab.py) e [`planning_scene_lab.py`](jaco_sim/scripts/planning_scene_lab.py)). A caixa (9 × 13 × 6 cm, 80 g, rótulo em uma única face) é colocada em $(-0{,}385;\,-0{,}240)$ m no frame da base, em uma de duas poses:

| Cenário | Pose da caixa | O que testa |
|---|---|---|
| `cima` | deitada, rótulo para o teto | percepção geométrica e manipulação (o OCR já lê na aproximação) |
| `lado` | em pé, rótulo numa face vertical | **percepção ativa**: de cima não se lê, e o NBV precisa orbitar a caixa |

> 📷 **[FOTO 3: os dois cenários]** Lado a lado: caixa no cenário `cima` (rótulo para cima) e no cenário `lado` (rótulo na face vertical).
<!-- ![Cenários cima e lado](docs/images/pipeline/03_cenarios.png) -->

---

### 3.2 Etapa 0: postura Home pela manipulabilidade

A medida de qualidade cinemática usada em **todo** o pipeline é o **menor valor singular da Jacobiana**, $\sigma_{\min}$. As linhas angulares são escaladas por um comprimento característico $L = 0{,}30$ m, para que metros e radianos tenham peso comparável:

$$
\tilde J(q) = \begin{bmatrix} J_v(q) \\ L\, J_\omega(q) \end{bmatrix}, \qquad
\sigma_{\min}(q) = \min_i \sigma_i\big(\tilde J(q)\big).
$$

$\sigma_{\min} \to 0$ indica proximidade de uma singularidade: o braço perde a capacidade de mover o efetuador em alguma direção. Os limiares vêm dos percentis de $\sigma_{\min}$ em 2000 configurações aleatórias (`--calibrate-sigma`):

| Limiar | Valor | Uso |
|---|---|---|
| $\sigma_{\text{hard}}$ | 0,02 | rejeita a configuração |
| $\sigma_{\text{soft}}$ | 0,05 | penaliza abaixo disso |
| $\sigma_{\text{ref}}$ | 0,10 | já conta como "saudável" |

A Home é a pose elevada sobre a bancada que maximiza $\sigma_{\min}$ (mínimo exigido: 0,08). Se nenhuma pose atinge 0,08, o sistema aceita a melhor pose acima de $\sigma_{\text{soft}}$.

---

### 3.3 Etapa 1: busca em grade, detecção e projeção 3D

**Grade.** A bancada ($X\in[-0{,}62;\,0{,}05]$, $Y\in[-0{,}45;\,-0{,}05]$ m) é dividida em células 3×3. Para cada célula, a câmera é posicionada a ~0,46 m de altura olhando para o centro da célula. Entre os *rolls* da câmera, fica o que dá maior $\sigma_{\min}$, e células sem IK válido são descartadas.

**Nivelamento da imagem.** Como a câmera está no punho, a imagem chega girada em torno do eixo óptico. O detector foi treinado com embalagens "em pé", então a imagem é desrotacionada por software. Seja $\mathbf{u}$ a vertical do mundo projetada no plano da imagem:

$$
\mathbf{u} = \frac{\mathbf{z}_w - (\mathbf{z}_w\!\cdot\!\mathbf{z}_c)\,\mathbf{z}_c}{\lVert\cdot\rVert},\qquad
\alpha = \operatorname{atan2}\big(\mathbf{u}\!\cdot\!\mathbf{x}_c,\; -\mathbf{u}\!\cdot\!\mathbf{y}_c\big).
$$

Se $|\alpha| > 10°$, a imagem é girada por $\alpha$ antes da detecção, e as caixas detectadas são levadas de volta ao quadro original.

**Detecção.** Faster R-CNN + FPN (`fasterrcnn_resnet50_fpn_v2`), treinado nas classes `blister`, `caixa` e `frasco`. Os detalhes do treinamento estão em [`med_detector/README.md`](med_detector/README.md).

**Projeção 3D da ROI** ([`pointcloud_3d.py`](med_detector/core/pointcloud_3d.py)). Cada pixel $(u,v)$ da caixa detectada, com profundidade $z$, é retroprojetado pelo modelo *pinhole* e levado para a base:

$$
\mathbf{P}_{\text{cam}} = \begin{bmatrix} (u-c_x)\,z/f_x \\ (v-c_y)\,z/f_y \\ z \end{bmatrix},\qquad
\mathbf{P}_{\text{base}} = T_{\text{base}}^{\text{cam}}\,\tilde{\mathbf{P}}_{\text{cam}}.
$$

Para separar a caixa do fundo, só entram pixels com $|z - \operatorname{med}(z)| \le 8$ cm. O centróide é a média dos pontos. A normal da superfície é o vetor singular de menor valor (SVD) dos pontos centrados, orientado para a câmera.

**Filtro temporal (3 quadros).** Um alvo só é confirmado se aparecer em 3 quadros consecutivos com dispersão espacial de no máximo 7 cm:

$$
\mathbf{p} = \operatorname{mediana}(\mathbf{p}_1,\mathbf{p}_2,\mathbf{p}_3),\qquad
\max_k \lVert\mathbf{p}_k-\mathbf{p}\rVert \le 0{,}07\text{ m},\qquad
\hat{\mathbf{n}} = \frac{\sum_k \hat{\mathbf{n}}_k}{\lVert\sum_k \hat{\mathbf{n}}_k\rVert}.
$$

Isso elimina falsos positivos de um único quadro. Nos testes, a confiança do detector ficou em ~0,97–0,99, com dispersão entre 0,0 e 1,2 cm.

> 📷 **[FOTO 4: grade + detecção]** (a) Células da grade sobre a bancada no RViz. (b) Imagem da câmera com a caixa detectada e a nuvem de pontos da ROI projetada na base.
<!-- ![Grade e detecção](docs/images/pipeline/04_grade_deteccao.png) -->

---

### 3.4 Etapa 2: travamento do olhar (gaze lock)

Dada uma posição de câmera $\mathbf{c}$ e o alvo $\mathbf{p}$, a orientação que faz a câmera **olhar para o alvo** (convenção óptica: $z$ para frente, $y$ para baixo na imagem) é:

$$
\mathbf{z}=\frac{\mathbf{p}-\mathbf{c}}{\lVert\mathbf{p}-\mathbf{c}\rVert},\quad
\mathbf{y}=-\frac{\mathbf{z}_w-(\mathbf{z}_w\!\cdot\!\mathbf{z})\mathbf{z}}{\lVert\cdot\rVert},\quad
\mathbf{x}=\mathbf{y}\times\mathbf{z},\quad
R_{\text{base}}^{\text{cam}} = [\mathbf{x}\;\mathbf{y}\;\mathbf{z}]\;R_z(\rho),
$$

em que $\rho$ é o *roll* em torno do eixo óptico, livre e escolhido pela manipulabilidade. A pose do punho que o IK resolve é $T_{\text{base}}^{\text{ee}} = T_{\text{base}}^{\text{cam}}\,(T_{\text{ee}}^{\text{cam}})^{-1}$. O erro de apontamento medido após o gaze lock ficou entre **0,3° e 0,6°**.

---

### 3.5 Etapa 3: aproximação com olhar travado e OCR

**Busca da pose de aproximação.** As poses candidatas são posições em coordenadas esféricas em torno do alvo:
* distância $d \in \{0{,}38;\,0{,}42;\,0{,}48\}$ m;
* elevação $\in \{65°, 56°, 48°, 40°\}$;
* deslocamentos de azimute e vários *rolls*.

Cada candidata passa por:
1. **Geometria:** alcance e altura mínima.
2. **IK:** TRAC-IK pelo `/compute_ik` do MoveIt, com checagem de colisão.
3. **Filtro anti-contorção:** custo de salto de juntas, margem dos batentes e singularidade (abaixo).
4. **Salto máximo de junta:** limite por junta.

O log da busca mostra quantas foram rejeitadas em cada filtro, por exemplo `validas=132 | ik_fail=31 | anti_fail=156 | jump_fail=269`.

**Custo anti-contorção** ([`nbv_melhorias.py`](med_detector/core/nbv_melhorias.py), `evaluate_ik_anti_contortion`). Juntas contínuas são primeiro trazidas para o representante mais próximo da referência, $q \leftarrow q_{\text{ref}} + \operatorname{wrap}_\pi(q-q_{\text{ref}})$, o que evita giros de 360°. Depois:

$$
c(q) = \underbrace{\mathbf{w}^\top|\Delta q| + 1{,}3\,\max_i\, w_i|\Delta q_i|}_{\text{salto de juntas}}
\;+\; 1{,}5\sum_i\Big(\tfrac{\max(0,\,m_{\text{soft}}-m_i)}{m_{\text{soft}}}\Big)^2
\;+\; 2{,}0\Big(\tfrac{\max(0,\,\sigma_{\text{soft}}-\sigma_{\min})}{\sigma_{\text{soft}}}\Big)^2,
$$

* $\mathbf{w} = [2{,}\,2{,}\,1{,}5{,}\,1{,}\,1{,}\,0{,}8]$: o ombro pesa mais que o punho.
* $m_i$: distância da junta $i$ ao batente mais próximo, com $m_{\text{soft}} = 0{,}35$ rad.
* Rejeição imediata se $m_i < 0{,}14$ rad ou $\sigma_{\min} < \sigma_{\text{hard}}$.

**Trajetória com olhar travado.** O movimento até a pose escolhida é um caminho cartesiano em que **cada waypoint** recalcula a orientação *look-at* para o alvo. A câmera nunca perde a caixa de vista. Nos testes, 100 % da trajetória foi executada assim. Quando uma fração não é viável, o trecho final é completado pelo IK pré-validado.

**OCR** ([`infer_ocr.py`](med_detector/core/infer_ocr.py), [`run_active_perception.py`](med_detector/core/run_active_perception.py)).
1. A ROI ganha 10 % de margem e passa pelo EasyOCR.
2. Se a confiança for baixa, o recorte é testado também a 90°, 180° e 270°.
3. O texto lido é casado com um vocabulário de medicamentos por *fuzzy matching* (`rapidfuzz`), e a confiança é o escore do casamento.
4. Entre as vistas, a leitura é fundida pelo **máximo**: $\text{conf}_{\text{ep}} = \max_k \text{conf}_k$.

> 📷 **[FOTO 5: aproximação]** Sequência da câmera se aproximando com o olhar travado, com o crop da ROI e o texto lido pelo OCR ("MICOFENOLATO, 0,82").
<!-- ![Aproximação com olhar travado e OCR](docs/images/pipeline/05_aproximacao_ocr.png) -->

---

### 3.6 Etapa 3.5: Next-Best-View (NBV)

O NBV é acionado **somente** se, depois da aproximação, $\text{conf}_{\text{ep}} < 0{,}65$. Ele escolhe, **sozinho**, de onde a câmera deve olhar em seguida, em até 2 vistas adicionais (`--max-nbv-views`).

#### (a) Geração de candidatos

As vistas são amostradas em **cones** em torno de uma direção de interesse $\hat{\mathbf{n}}$. Com $\hat{\mathbf{u}},\hat{\mathbf{v}}$ formando uma base ortonormal do plano perpendicular a $\hat{\mathbf{n}}$, cada candidato é:

$$
\hat{\mathbf{d}}(\theta,\varphi) = \cos\theta\,\hat{\mathbf{n}} + \sin\theta\,(\cos\varphi\,\hat{\mathbf{u}} + \sin\varphi\,\hat{\mathbf{v}}),\qquad
\mathbf{c} = \mathbf{p} + D\,\hat{\mathbf{d}},
$$

* **$\theta$:** ângulo de incidência em relação à normal.
* **$\varphi$:** azimute em torno da normal, com 8 valores.
* **$D \in \{0{,}36;\,0{,}42;\,0{,}48\}$ m:** distância até o alvo.
* **Roll:** 13 rolls da câmera por candidato.

A orientação de cada candidato é a *look-at* da Seção 3.4.

Como o rótulo pode estar na tampa **ou** numa face lateral, quando a normal medida é a da tampa ($|\hat n_z| > 0{,}7$) são gerados dois conjuntos:
* **cone da tampa:** $\theta \in \{0, 15, 30, 45\}°$;
* **8 cones laterais:** normais horizontais a cada 45°, começando pela face voltada para a base, com $\theta \in \{0, 20, 35, 50\}°$.

No log isso aparece como `ConeTampa+Lateral`, com cerca de 2 a 12 mil candidatos brutos.

#### (b) Filtros de viabilidade

Os candidatos passam, em ordem, pelos filtros abaixo, e o log conta cada um:

| Filtro | Rejeita |
|---|---|
| `r_base` | câmera fora do alcance radial do braço |
| `z_baixo` | câmera abaixo de $p_z + 0{,}12$ m |
| `visitada` | posição próxima de uma vista já feita |
| `ee_geom` | punho em posição geometricamente inviável |
| `ik_fail` | sem solução de IK com colisão |
| `anti_fail` | custo anti-contorção ou $\sigma_{\min}$ inaceitável |
| `jump_fail` | salto de junta acima de 2,0 rad |

Exemplo real: `brutos=2145 | r_base=533 | z_baixo=845 | visitada=13 | ee_geom=93 | testados_IK=110 -> validas=10`.

#### (c) Função de utilidade

Cada vista viável recebe a utilidade ([`nbv_melhorias.py`](med_detector/core/nbv_melhorias.py), `score_candidate`):

$$
U = 1{,}0\cdot\underbrace{P_{\text{OCR}}(\theta,D)\,\big(0{,}5+0{,}5\,\nu\big)}_{\text{informação}}
\;+\; 0{,}3\cdot\underbrace{\Big(1-\min\big(\tfrac{c(q)}{6},\,1\big)\Big)}_{\text{custo cinemático}}
\;+\; 0{,}3\cdot\underbrace{\min\Big(\tfrac{\sigma_{\min}(q)}{\sigma_{\text{ref}}},\,1\Big)}_{\text{manipulabilidade}}
$$

* **Prior de legibilidade do OCR:** a leitura é melhor de frente ($\theta$ pequeno) e perto da distância ótima. A distância foi ajustada aos episódios do loop v1: 0,36–0,42 m leu 4/4 e 0,48 m leu 0/2.
  $$P_{\text{OCR}}(\theta, D) = \cos^2\theta\;\exp\!\Big(-\frac{(D-0{,}40)^2}{2\cdot 0{,}06^2}\Big)$$
* **Novidade:** premia ângulos ainda não vistos. $\delta$ é a menor separação angular entre o raio da nova vista e os raios das vistas já visitadas.
  $$\nu = 1-e^{-\delta/0{,}35}$$
* **Termos cinemáticos:** $c(q)$ é o custo anti-contorção da Seção 3.5, e $\sigma_{\min}$ satura em $\sigma_{\text{ref}}$ (mais que o saudável não ganha pontos).

Todos os termos ficam em $[0,1]$ antes de serem ponderados, para que os pesos tenham significado.

#### (d) Execução, parada e consistência

1. O robô vai até a vista de maior $U$ com a trajetória de olhar travado, detecta, roda o OCR e funde a confiança.
2. **Critério de parada:** $\text{conf}_{\text{ep}} \ge 0{,}65$, ou o número máximo de vistas atingido.
3. **Histerese:** depois de alguma leitura, só se troca de vista se $U_{\text{nova}} > U_{\text{atual}} + 0{,}05$. Isso evita oscilar entre vistas parecidas.
4. **Consistência geométrica:** a geometria de uma vista do NBV (centróide, tamanho, eixo de pinça, altura da tampa) só substitui a estimativa atual se o centróide novo estiver a menos de 5 cm no plano e 4 cm na vertical. Vistas oblíquas podem segmentar o fundo junto com a caixa. Nesse caso só o OCR da vista é aproveitado.

**Exemplo real (cenário `lado`).** A confiança do OCR foi 0,00 na grade e 0,00 na aproximação. A 1ª vista do NBV, `ConeNormal(θ=25°, D=0,42 m)` com $U=0{,}931$, leu **MICOFENOLATO com confiança 0,86** e o NBV terminou.

> 📷 **[FOTO 6: candidatos do NBV]** Nuvem de posições candidatas (cones da tampa e laterais) em torno da caixa no RViz, coloridas pela utilidade $U$, com a vista escolhida em destaque.
<!-- ![Candidatos do NBV](docs/images/pipeline/06_nbv_candidatos.png) -->

> 📷 **[FOTO 7: antes/depois do NBV]** Imagem da câmera na aproximação (rótulo invisível, OCR 0,00) e na vista escolhida pelo NBV (rótulo legível, OCR 0,86).
<!-- ![Antes e depois do NBV](docs/images/pipeline/07_nbv_antes_depois.png) -->

---

### 3.7 Etapa 4: pega e elevação

A pega foi a etapa que exigiu mais engenharia. Os detalhes abaixo explicam **por que** cada decisão foi tomada.

#### (a) Geometria da caixa a partir da nuvem

* **Eixo de pinça** (o lado menor da tampa, ao longo do qual os dedos fecham). Usa-se o **retângulo de área mínima** dos pontos do topo ($z > z_{p95} - 1{,}2$ cm), com extensões robustas por percentis:
  $$\alpha^\star = \arg\min_{\alpha\in[0°,90°)} E_u(\alpha)\,E_v(\alpha),\qquad E_u(\alpha) = P_{97}(\mathbf{x}\!\cdot\!\hat{\mathbf{u}}_\alpha) - P_3(\mathbf{x}\!\cdot\!\hat{\mathbf{u}}_\alpha).$$
  O eixo de pinça é a direção do lado menor. A PCA simples foi abandonada porque os pixels "voadores" da borda de trás se espalham ao longo do raio de visão da câmera e puxavam o eixo: num episódio real o erro foi de ~70° e a caixa girou 54° na garra. Com o retângulo, o erro medido foi de **4°**.
* **Centro da caixa:** é o centro desse mesmo retângulo, $\mathbf{c} = \tfrac12(P_3+P_{97})$ ao longo dos dois eixos, e não o centróide da ROI. O centróide é puxado para as faces laterais visíveis: no loop v1 ficou ~2,5 cm deslocado para o lado da câmera em todos os episódios. O centro da tampa só é usado se estiver a menos de 4 cm do centróide.
* **Altura da tampa:** $z_{\text{tampa}} = P_{97}(z)$ dos pontos. O centróide da ROI fica puxado para as faces laterais visíveis: no cenário `lado`, "centróide + meia altura" dava 6,8 cm, contra 9,0 cm reais.

#### (b) Orientação da garra

A busca percorre inclinações (*tilt*) de 0° (pega vertical) até 60°, e de 65° a 95° como alternativa. Com o eixo de pinça conhecido, o *yaw* é amostrado a cada 5° e só entram os alinhados (primeiro até 12°, depois até 25°, e por último orientação livre). Para cada orientação, a direção de fechamento dos dedos, medida pelo TF entre o dedo 1 e o ponto médio dos dedos 2 e 3, é levada ao mundo, $\hat{\mathbf{c}}_w$. A orientação só é aceita se estiver alinhada ao eixo de pinça $\hat{\mathbf{a}}$:

$$
|\hat{\mathbf{c}}_w\cdot\hat{\mathbf{a}}| \ge \cos 12° \quad(\text{depois } \cos 25°).
$$

Entre as orientações com IK válido, escolhe-se a de menor $c(q) - 25\,\sigma_{\min}$. A mesma orientação é mantida na pré-pega, na descida e na elevação, para que o punho não gire no meio do movimento.

#### (c) Altura da pega pela cinemática real dos dedos

A cinemática direta dos dedos, calculada pelo URDF e pelas malhas `finger_proximal`/`finger_distal`, mostra que o segmento distal aponta **para fora e para baixo**. Ao fechar, a ponta **desce até 4,2 cm abaixo** do frame do efetuador. A tabela mostra a altura $h$ acima do efetuador e o raio $r$:

| ângulo do dedo $q$ | junta do meio ($h$, $r$) | ponta do dedo ($h$, $r$) |
|---|---|---|
| 0,0 (aberto) | +2,1 cm, 6,8 cm | −0,1 cm, 10,5 cm |
| 0,6 | +0,5 cm, 4,8 cm | −3,5 cm, 6,7 cm |
| 0,9 | +0,2 cm, 3,6 cm | −4,2 cm, 4,2 cm |

Por isso a altura do efetuador é

$$
z_{\text{EE}} = \max\big(z_{\text{tampa}} + 0{,}015,\;\; z_{\text{mesa}} + 0{,}042 + 0{,}010\big).
$$

O primeiro termo garante que, no contato ($q \approx 0{,}75$), a junta do meio passe acima da borda da tampa. O segundo garante que as pontas não toquem a mesa. Antes dessa correção, as pontas batiam na mesa e travavam os dedos em ~0 rad.

O **centro da abertura** dos 3 dedos não fica no eixo do efetuador, porque o dedo 1 fica de um lado e os dedos 2 e 3 do outro. O deslocamento é medido pelo TF e compensado em $xy$.

#### (d) Fechamento balanceado

Cada dedo é controlado por um P puro com saturação, $\tau_i = \operatorname{sat}_{\pm 2\,\text{N·m}}\big(K_p (q_i^\ast - q_i)\big)$, com $K_p = 10$. Com alvo "fechado" ($q^\ast = 1{,}2$), os três dedos saturam em 2 N·m. O dedo 1, sozinho de um lado, empurra com 2 N·m contra **4 N·m** dos dedos 2 e 3. Não existe equilíbrio: a caixa é empurrada contra o dedo 1, que passa do batente.

Solução:
1. Fechar devagar, numa rampa de 4 s.
2. Detectar o contato de cada dedo, quando ele fica parado ($|\Delta q_i| < 0{,}01$ rad em 0,4 s).
3. Comandar $q_i^\ast = q_i^{\text{contato}} + 0{,}12$ rad, cerca de 1,2 N·m, abaixo da saturação.

Fora da saturação, o sistema acha sozinho um equilíbrio em que o dedo 1 recua um pouco ($e_1 \approx e_2 + e_3$, com $e_i = q_i^\ast - q_i$). Além disso, a tolerância de trajetória do controlador (0,05 rad no yaml) foi desligada nesse comando. Com ela ligada, o controlador **abortava** quando o dedo encostava na caixa e passava a segurar a posição atual, ou seja, força zero.

O plugin `gazebo_grasp_fix` prende a caixa à garra quando detecta contato estável dos dedos. Isso evita que o contato rígido do ODE ejete a caixa.

#### (e) Verificação física

* **Segurando:** a média dos ângulos dos dedos precisa ficar em $[0{,}12;\,1{,}10]$ rad. Perto de 0 significa dedos bloqueados ou empurrados; ~1,2 significa que fecharam no vazio.
* **Sucesso da elevação:** a pose real da caixa, lida de `/gazebo/model_states` e levada ao frame da base como $T_{\text{base}}^{\text{caixa}} = (T_w^{\text{robô}}\,T_{\text{root}}^{\text{base}})^{-1}\,T_w^{\text{caixa}}$, precisa subir pelo menos 5 cm. Sem isso o episódio **não** conta como sucesso, mesmo que o braço tenha subido.

> 📷 **[FOTO 8: pega]** Close dos 3 dedos envolvendo a caixa (vista lateral no Gazebo), mostrando a palma acima da tampa e as pontas nas faces laterais.
<!-- ![Pega](docs/images/pipeline/08_pega.png) -->

---

### 3.8 Etapas 5 e 6: colocação e retorno

1. **Transporte:** o robô leva a caixa até acima do destino (padrão $(-0{,}40;\,0{,}05)$ m, configurável com `--place-xy`) na altura da elevação, com a mesma orientação de garra. A caixa continua anexada no MoveIt, que a considera no planejamento de colisões.
2. **Descida:** a caixa é desanexada do MoveIt, porque com o tamanho *estimado* ela "colidiria" com a mesa. O efetuador desce até $z_{\text{EE}}^{\text{pega}} + 1{,}2$ cm, deixando o fundo da caixa ~1 cm acima da mesa.
3. **Soltura:** os dedos abrem e a garra sobe.
4. **Verificação no Gazebo:** a colocação conta como bem-sucedida se o erro do centro for de até 3 cm, a caixa estiver apoiada na mesa ($|c_z - h/2| < 2$ cm) e tiver inclinado menos de 15° em relação à pose inicial.
5. **Retorno:** o robô volta ao Home e fecha a garra.

> 📷 **[FOTO 9: colocação]** A caixa sendo depositada no destino e o braço de volta ao Home.
<!-- ![Colocação](docs/images/pipeline/09_colocacao.png) -->

---

### 3.9 Loop de episódios e métricas

`--episodes N` executa N episódios. Entre eles, a caixa é recolocada pelo simulador (`/gazebo/set_model_state`) na pose inicial. Com `--jitter`, a pose recebe um deslocamento de até ±3 cm e uma rotação de até ±20°.

Cada episódio grava `outputs/nbv/gazebo_nbv_episode_XX.json`, e o conjunto vai para `outputs/nbv/gazebo_nbv_episodios.json`. No fim, o terminal imprime um resumo com:
* **taxas** de detecção, OCR confirmado, NBV acionado, pega, colocação e retorno ao Home;
* **erros médios** da percepção (centróide), do eixo de pinça e da colocação, todos medidos contra a verdade do Gazebo;
* **tempo médio** por episódio.

**Desenho experimental sugerido:**

| Condição | Episódios | Mede |
|---|---|---|
| `cima` + `--jitter` | 10 | robustez da percepção geométrica e da pega |
| `lado` + `--jitter`, NBV ligado | 10 | percepção ativa completa |
| `lado` + `--jitter`, `--max-nbv-views 0` | 10 | **grupo de controle**: o que se perde sem NBV |

---

### 3.10 Decisões de infraestrutura (e o porquê)

| Problema | Causa | Solução |
|---|---|---|
| IK rejeitava poses válidas perto da mesa | o plugin IKFast embrulha ângulos em $[-\pi,\pi]$, mas as juntas 2 e 3 do Jaco vivem em $[0{,}82;\,5{,}46]$ e $[0{,}33;\,5{,}95]$ rad. O teste de ida e volta FK→IK teve 36–48 % de sucesso | troca para **TRAC-IK** (100 % no mesmo teste, [`diag_ik_coverage.py`](med_detector/core/diag_ik_coverage.py)) |
| Juntas contínuas acumulando $2\pi$ | o `gazebo_ros_control` acumula voltas, e o `set_model_configuration` não as zera | desenrolamento físico lento, sem tolerância de trajetória, esperando o braço assentar |
| Garra via MoveIt dava `TIMED_OUT` | os dedos no Gazebo são mais lentos que a trajetória planejada | comando direto no `effort_finger_trajectory_controller`, acompanhando a posição real |
| Caixa ejetada ao fechar | contato rígido do ODE com um objeto leve | plugin `gazebo_grasp_fix` + atrito e rigidez de contato nos dedos e na caixa |
| OCR lia o nome errado | "MICOFENOLATO" não estava no vocabulário | vocabulário atualizado |

---

## 💻 Como Rodar

### Pré-requisitos (dentro do container `kinova_hardware`)

<details>
<summary><b>TRAC-IK no MoveIt</b> (necessário; a configuração não está versionada neste repositório)</summary>

```bash
apt-get install -y ros-noetic-trac-ik-kinematics-plugin
F=/root/catkin_ws/src/kinova-ros/kinova_moveit/robot_configs/j2n6s300_moveit_config/config/kinematics.yaml
cp $F $F.bak_ikfast
cat > $F <<'EOF'
arm:
  kinematics_solver: trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.05
  solve_type: Distance
EOF
```
</details>

<details>
<summary><b>Plugin <code>gazebo_grasp_fix</code></b> (compilado do código-fonte; não há pacote apt para o Noetic)</summary>

```bash
cd /root/catkin_ws/src
git clone https://github.com/JenniferBuehler/gazebo-pkgs.git
git clone https://github.com/JenniferBuehler/general-message-pkgs.git
cd /root/catkin_ws
deactivate 2>/dev/null   # fora de qualquer venv Python
catkin_make -DCATKIN_WHITELIST_PACKAGES="gazebo_grasp_plugin;gazebo_version_helpers;object_msgs"
catkin_make -DCATKIN_WHITELIST_PACKAGES=""
```
Ao subir o Gazebo, o Terminal 1 deve mostrar `Loading grasp-fix plugin` e os 6 links dos dedos registrados.
</details>

<details>
<summary><b>Modelo dinâmico da caixa</b></summary>

```bash
cp /root/catkin_ws/src/my_workspace/jaco_sim/scripts/caixa_micofenolato_dinamica.sdf \
   /root/catkin_ws/src/my_workspace/jaco_sim/models/caixa_micofenolato/model.sdf
```
</details>

### Simulação + pipeline (3 terminais)

```bash
# No host
xhost +local:docker && docker start -ai kinova_hardware
```

| Terminal | Comando |
|---|---|
| **1: Gazebo** | `source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash && roslaunch jaco_sim jaco_realsense.launch` |
| **2: MoveIt** | `docker exec -it kinova_hardware bash`, depois `source ...` e `roslaunch j2n6s300_moveit_config j2n6s300_gazebo_demo.launch` (espere *"You can start planning now!"*) |
| **3: Pipeline** | comandos abaixo |

```bash
# Terminal 3
source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash
cd /root/catkin_ws/src/my_workspace/med_detector && source .venv_docker/bin/activate   # .venv_docker, não .venv

# cena: escolha o cenário (cima | lado). Também recoloca a caixa no lugar.
rosrun jaco_sim sync_gazebo_lab.py lado && rosrun jaco_sim planning_scene_lab.py lado

# episódio completo
PYTHONUNBUFFERED=1 PYTHONPATH="$PYTHONPATH:.:core" stdbuf -oL -eL python3 -u core/gazebo_nbv_node.py \
  joint_states:=/j2n6s300/joint_states 2>&1 | tee /tmp/episodio.log
```

**Opções úteis** do `gazebo_nbv_node.py`:

| Opção | Efeito |
|---|---|
| `--grasp-only` | pula as Etapas 1–3 e usa a pose **real** da caixa (isola a manipulação) |
| `--episodes N` | loop de N episódios com reset da caixa |
| `--jitter` | variação de ±3 cm e ±20° na caixa a cada reset |
| `--place-xy X Y` | destino da caixa no frame da base (padrão `-0.40 0.05`) |
| `--no-place` | termina após a elevação |
| `--max-nbv-views K` | máximo de vistas do NBV (`0` desliga o NBV: grupo de controle) |
| `--no-require-ocr` | pega mesmo sem confirmar o rótulo (por padrão o robô **só pega com o rótulo confirmado**) |
| `--ocr-conf-thresh C` | limiar de confiança do OCR que dispara o NBV (padrão 0,65) |
| `--calibrate-sigma` | imprime os percentis de $\sigma_{\min}$ e sai |

### Hardware real (laboratório)

No laboratório, o ROS roda nativamente (sem Docker) no Ubuntu 20.04 com o modelo físico `j2n6s300`:

1. **Permissão USB (udev):**
   ```bash
   echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="22cd", MODE="0666"' | sudo tee /etc/udev/rules.d/99-kinova.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
2. **Driver do robô (Terminal 1):**
   ```bash
   source ~/jaco_ws/devel/setup.bash
   roslaunch kinova_bringup kinova_robot.launch kinova_robotType:=j2n6s300
   ```
3. **Testes de FK e IK (Terminal 2):**
   ```bash
   source /opt/ros/noetic/setup.bash && source ~/jaco_ws/devel/setup.bash
   python3 tests/fk/fk_dh_vs_tf.py
   python3 tests/ik/ik_real_test.py
   ```
   > ⚠️ **Atenção:** o `ik_real_test.py` movimenta o robô físico. Mantenha o botão de emergência acessível.

### Calibração hand-eye (simulação)

```bash
roslaunch jaco_sim jaco_realsense.launch
rosrun jaco_perception coleta_poses_calibracao.py
rosrun jaco_perception calibrar_handeye.py
```

---

## 🚧 Limitações Conhecidas e Próximos Passos

Estes pontos precisam ser tratados ou declarados antes de qualquer publicação:

1. **$P_{\text{OCR}}(\theta, D)$ ainda é heurístico.** A forma $\cos^2\theta$ foi escolhida à mão. A parte da distância foi ajustada com apenas 6 vistas do loop v1. *Próximo passo:* medir no simulador a confiança do OCR em função de ângulo e distância e ajustar a curva.
2. **O NBV não mantém uma crença sobre a face do rótulo.** As faces candidatas entram com a mesma prioridade a priori. Uma vista sem leitura não reduz explicitamente a probabilidade daquela face; a "novidade" só afasta de ângulos já vistos. Num episódio do loop, o NBV escolheu o cone da tampa ($\theta=0$, ao longo de uma normal estimada inclinada), onde o rótulo não estava. *Próximo passo:* uma distribuição sobre as faces, atualizada a cada vista, com escolha por **ganho de informação esperado**.
3. **O cenário `lado` pode favorecer o método.** Os cones laterais começam pela face voltada para a base, e é nessa face que o rótulo está. *Próximo passo:* testar com o rótulo nas outras faces.
4. **A fusão do OCR é pelo máximo** entre vistas, não uma fusão probabilística.
5. **Apenas simulação**, com uma caixa e um medicamento. A câmera simulada não tem o ruído da D435 real. O reset entre episódios é feito pelo simulador.
6. **A caixa desliza 1,5–1,7 cm ao fechar** (o dedo 1 recua contra os dedos 2 e 3). Isso fica dentro da tolerância, mas se propaga para a colocação.
7. **O Home às vezes falha na 1ª tentativa** (`CONTROL_FAILED`/`TIMED_OUT` logo após um movimento) e passa na seguinte. A causa raiz ainda não foi isolada.
8. **Grupos de controle pendentes:** sem NBV, vista aleatória e órbita fixa. São eles que quantificam a contribuição do NBV.

---

## 📁 Estrutura do Repositório

```text
.
├── docs/
│   ├── contratos.md                # Contratos de tópicos, TFs e interfaces entre pacotes
│   ├── roteiro-medicao-lab.md      # Procedimento de medição física no laboratório
│   ├── pipeline/open.md            # Sequência de comandos do dia a dia
│   └── images/                     # Figuras (calibração e pipeline/)
├── jaco_sim/                       # URDF/Xacro (Jaco + D435 + grasp_fix), cenas do laboratório e launch files
│   └── scripts/                    # sync_gazebo_lab.py, planning_scene_lab.py (cenários cima|lado)
├── jaco_perception/                # Coleta de poses, calibração AX=XB (handeye.yaml) e percepção 3D
├── med_detector/                   # Detector (Faster R-CNN), OCR e o pipeline de percepção ativa
│   └── core/
│       ├── gazebo_nbv_node.py      # Nó ROS: Etapas 0–6, NBV, pega, colocação, loop
│       ├── nbv_melhorias.py        # σ_min, custo anti-contorção, cones e utilidade do NBV
│       ├── pointcloud_3d.py        # Retroprojeção da ROI e normal por SVD
│       ├── run_active_perception.py / infer_ocr.py   # OCR + vocabulário
│       └── diag_ik.py / diag_ik_coverage.py          # Diagnóstico de alcance e cobertura do IK
├── jaco_active_viewpoint/          # Planejamento de ponto de vista (protótipos)
├── jaco_grasp/                     # Geração e filtragem de candidatos de preensão
├── jaco_execution/                 # Máquina de estados e execução segura via MoveIt
├── src/                            # Cinemática analítica DH (parameters.py, dh_classic.py)
└── tests/                          # Suítes de validação (fk, ik, sim, perception, active, grasp, execution)
```
