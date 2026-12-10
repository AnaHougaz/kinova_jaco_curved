
# Pipeline 1: Coleta de Poses para Calibração (`coleta_poses_calibracao.py`)

> **Voltar:** [[00_Mapa_Arquitetura]] | **Próximo:** [[02_CMD_Calibracao_HandEye]] | **Artefatos:** [[03_Artefatos_Simulacao]]

---

## 1. Onde Executa e Comando

* **Ambiente:** Host Linux $\rightarrow$ Container `kinova_hardware` (**Terminal 3**).
* **Pré-requisito:** Simulação Gazebo + MoveIt ativa no Terminal 1.
* **Comando:**
```bash
docker exec -it -u root kinova_hardware bash -c "source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash && rosrun jaco_perception coleta_poses_calibracao.py"
```

---

## 2. O que Acontece nos Simuladores

* **MoveIt (`PlanningSceneInterface`):** Lê o modelo `mesa_robo` do arquivo `jaco_lab.world` e cadastra a bancada como caixa de colisão para impedir que o planejador atravesse a mesa.
* **Gazebo:** O manipulador `j2n6s300` percorre **10 poses distintas** acima do tabuleiro (`[0.250, -0.150, 0.0025] m`), variando altura (`0,41 m` a `0,55 m`), deslocamento lateral (*off-center*) e rotação de punho (*roll*).
* **RViz:** Acompanha o movimento das 6 juntas em tempo real via `/j2n6s300/joint_states`.

---

## 3. Funcionamento Interno do Código

1. **Orientação (`look_at`):** Constrói matrizes $4 \times 4$ apontando o eixo frontal do punho (`j2n6s300_end_effector`) diretamente para o centro do tabuleiro.
2. **Cinemática Inversa (`PyKDL`):** Converte cada pose cartesiana em 6 ângulos de junta usando `ChainIkSolverPos_LMA` e verifica os limites mecânicos definidos no URDF antes de acionar o MoveIt (`set_joint_value_target`).
3. **Sincronização Anti-Lag do Gazebo:** Mantém assinatura contínua em `/camera/color/image_raw` e aguarda o contador `header.seq` avançar pelo menos 2 quadros após o braço estabilizar, evitando capturar imagens antigas do buffer.
4. **Visão Computacional (`OpenCV`):** Detecta os **54 cantos internos** (`9×6`) com `findChessboardCorners` + refinamento `cornerSubPix` (`11×11`) e estima $T_{\text{cam}}^{\text{alvo}}$ via `cv2.solvePnP` (`SOLVEPNP_IPPE`).

---

## 4. Entradas, Saídas e Arquivos

* **Tópicos ROS lidos:** `/j2n6s300/joint_states`, `/camera/color/image_raw`, `/camera/color/camera_info` e TF `j2n6s300_link_base -> j2n6s300_end_effector`.
* **Arquivo lido:** `jaco_sim/worlds/jaco_lab.world`.
* **Arquivo gerado:** `jaco_perception/config/amostras_handeye.json` (10 pares sincronizados).
