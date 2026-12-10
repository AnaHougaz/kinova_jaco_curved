
# Pipeline 2: Cálculo e Validação Hand-Eye (`calibrar_handeye.py`)

> **Voltar:** [[00_Mapa_Arquitetura]] | **Anterior:** [[01_CMD_Coleta_Poses]] | **Artefatos:** [[03_Artefatos_Simulacao]]

---

## 1. Onde Executa e Comando

* **Ambiente:** Host Linux $\rightarrow$ Container `kinova_hardware` (**Terminal 3**).
* **Comando:**
```bash
docker exec -it -u root kinova_hardware bash -c "source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash && rosrun jaco_perception calibrar_handeye.py"
```

---

## 2. Justificativa Geométrica e Experimental

* **Posição do alvo (`[0.250, -0.150, 0.0025] m`):**
* $Z = 0.0025\text{ m}$ corresponde à metade da espessura da placa (`5 mm`) apoiada sobre a bancada ($Z = 0$).
* Raio horizontal de $\approx 0,29\text{ m}$ posiciona o alvo na região central de maior manipulabilidade do `j2n6s300` (alcance máximo $\approx 0,90\text{ m}$), longe de singularidades da coluna central e com folga angular para movimentos orbitais.

* **Faixa de alturas (`0,41 m` a `0,55 m`):**
* Abaixo de `0,41 m`, inclinações laterais cortam os cantos externos no FOV da RealSense D435 ($\approx 69^\circ \times 42^\circ$).
* Acima de `0,55 m`, a densidade de pixels por célula (`30 mm`) em `640×480` cai e o braço se aproxima do limite superior de alcance ao inclinar o punho.
* A amplitude de `14 cm` em profundidade evita degenerescência planar no sistema $AX = XB$.

---

## 3. Resultados e Comparativo dos Solvers ($AX = XB$)

Comparação frente ao gabarito nominal do URDF (`t = [0.0706, 0.0175, -0.0675] m`, `RPY = [0.0°, 0.0°, 0.0°]`):

| Algoritmo | Translação `[x, y, z]` (m) | Erro de Translação | Rotação `RPY` (graus) |
| --- | --- | --- | --- |
| **ANDREFF (Selecionado)** | **`[0.0737, 0.0171, -0.0656]`** | **`3,69 mm`** | **`[-0.27, 0.13, -0.06]`** |
| TSAI | `[0.0650, 0.0171, -0.0657]` | `5,92 mm` | `[-0.28, 0.13, -0.05]` |
| PARK | `[0.0650, 0.0170, -0.0657]` | `5,92 mm` | `[-0.32, 0.13, -0.05]` |
| HORAUD | `[0.0650, 0.0171, -0.0657]` | `5,92 mm` | `[-0.28, 0.13, -0.05]` |
| DANIILIDIS | `[0.0639, 0.0172, -0.0655]` | `7,00 mm` | `[-0.26, 0.13, -0.06]` |

* **Reconstrução do alvo na base (`j2n6s300_link_base`):** Média **`[0.2503, -0.1497, -0.0002] m`** com desvio padrão **`[1,3 mm, 1,9 mm, 0,4 mm]`** nas 10 amostras.

---

## 4. Validação Visual (54 Cantos e Eixos 3D PnP)

![[tabuleiro_calibracao.png]]

---

## 5. Arquivo Gerado

* **`jaco_perception/config/handeye.yaml`:** Matriz homogênea $4 \times 4$ ($T_{\text{ee}}^{\text{cam}}$) usada para publicar a TF `camera_calibrada_optical` e reprojetar a nuvem `/camera/points_calibrados` no RViz.
