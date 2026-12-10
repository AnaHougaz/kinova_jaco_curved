
# Artefatos e Arquivos de Configuração do Projeto

> **Voltar:** [[00_Mapa_Arquitetura]]

---

## 1. `jaco_sim/worlds/jaco_lab.world`

* **Formato:** SDF (Simulation Description Format) lido pelo Gazebo e pelo `coleta_poses_calibracao.py`.
* **O que define:**
* Iluminação e física do ambiente simulado.
* `mesa_robo`: geometria e pose da bancada de trabalho (usada pelo MoveIt para evitar colisões).
* `tabuleiro_calibracao`: placa planar de espessura `5 mm` posicionada em `[0.250, -0.150, 0.0025] m` com textura de xadrez `9×6` (`30 mm` por quadrado).

---

## 2. `jaco_perception/config/amostras_handeye.json`

* **Gerado por:** [[01_CMD_Coleta_Poses]] (`coleta_poses_calibracao.py`).
* **Estrutura:** Lista de 10 dicionários contendo:
* `T_base_ee`: matriz homogênea $4 \times 4$ da base do robô (`j2n6s300_link_base`) até o punho (`j2n6s300_end_effector`), lida via `tf2`.
* `T_cam_alvo`: matriz homogênea $4 \times 4$ do frame da câmera até a origem do tabuleiro, estimada via `cv2.solvePnP` (`SOLVEPNP_IPPE`).

---

## 3. `jaco_perception/config/handeye.yaml`

* **Gerado por:** [[02_CMD_Calibracao_HandEye]] (`calibrar_handeye.py`).
* **Estrutura:** Contém a matriz extrínseca calibrada $T_{\text{ee}}^{\text{cam}}$ (`T_ee_cam`), vetor de translação, matriz de rotação $3 \times 3$ e métricas de validação.
* **Consumo futuro:** Será carregado diretamente pelos nós de **Percepção Ativa (`jaco_active_viewpoint`)** para transformar nuvens de pontos da RealSense D435 para o referencial da base do Jaco.
