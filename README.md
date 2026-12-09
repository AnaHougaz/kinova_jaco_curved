# Kinova Jaco Gen2 (`j2n6s300`) — Cinemática, Calibração Eye-in-Hand e Percepção Ativa

> 🌿 **Branch atual: `feat/hand-eye-calibration`**
> Integração do manipulador **Kinova Jaco Gen2** com punho curvo (`j2n6s300`) e câmera RGB-D **Intel RealSense D435** em configuração *eye-in-hand*, cobrindo validação cinemática (FK/IK), calibração extrínseca ($AX = XB$), percepção 3D e planejamento de ponto de vista ativo (*Active Viewpoint*).

---

## 📊 Resultados Consolidados

| Etapa | Ambiente | Modelo | Métrica Principal | Resultado | Código / Config |
|---|---|---|---|---|---|
| **Cinemática Direta (FK)** | Hardware Real | `j2n6s300` | Erro de Posição / Orientação | **0,076 mm** / **0,0000°** | [fk_dh_vs_tf.py](tests/fk/fk_dh_vs_tf.py) |
| **Cinemática Inversa (IK)** | Hardware Real | `j2n6s300` | Erro em Laço Fechado | **0,076 mm** | [ik_real_test.py](tests/ik/ik_real_test.py) |
| **FK / IK (Simulação)** | Gazebo | `j2n6s300` | Erro de Posição / Orientação | **0,070 mm** / **0,0009°** | [jaco_sim/](jaco_sim/) |
| **Calibração Eye-in-Hand** | Gazebo + D435 | `j2n6s300` | Erro de Translação / Rotação | **3,69 mm** / **< 0,3°** | [handeye.yaml](jaco_perception/config/handeye.yaml) |
| **Consistência Espacial** | Gazebo + D435 | `j2n6s300` | Desvio do Alvo na Base (`X, Y, Z`) | **[1,3; 1,9; 0,4] mm** | [calibrar_handeye.py](jaco_perception/scripts/calibrar_handeye.py) |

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

## 💻 Como Rodar a Simulação e a Calibração (Docker + Gazebo)

```bash
# 1. No host (fora do Docker)
xhost +local:docker
docker start -ai kinova_hardware

# 2. Dentro do container: iniciar simulação + MoveIt + RealSense D435
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
roslaunch jaco_sim jaco_realsense.launch

# 3. Em outro terminal no container: reproduzir coleta e calibração hand-eye
rosrun jaco_perception coleta_poses_calibracao.py
rosrun jaco_perception calibrar_handeye.py

🖥️ Rotina de Execução no Laboratório (Hardware Real)

No laboratório, o ROS roda nativamente (sem Docker) no Ubuntu 20.04 com o modelo físico j2n6s300:

    Permissão USB (udev):
    Bash

    echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="22cd", MODE="0666"' | sudo tee /etc/udev/rules.d/99-kinova.rules
    sudo udevadm control --reload-rules && sudo udevadm trigger

    Driver do robô (Terminal 1):
    Bash

    source ~/jaco_ws/devel/setup.bash
    roslaunch kinova_bringup kinova_robot.launch kinova_robotType:=j2n6s300

    Testes de FK e IK (Terminal 2):
    Bash

    source /opt/ros/noetic/setup.bash && source ~/jaco_ws/devel/setup.bash
    python3 tests/fk/fk_dh_vs_tf.py
    python3 tests/ik/ik_real_test.py

        ⚠️ Atenção: O ik_real_test.py movimenta o robô físico. Mantenha o botão de emergência acessível.

📁 Estrutura do Repositório
Plaintext

.
├── docs/
│   ├── contratos.md                # Contratos de tópicos, TFs e interfaces entre pacotes
│   ├── roteiro-medicao-lab.md      # Procedimento de medição física no laboratório
│   └── images/
│       └── tabuleiro_calibracao.png
├── jaco_sim/                       # Descrição URDF/Xacro (Jaco + D435), mundos Gazebo e launch files
├── jaco_perception/                # Coleta de poses, calibração AX=XB (handeye.yaml) e percepção 3D
├── jaco_active_viewpoint/          # Planejamento de próximo melhor ponto de vista (NBV)
├── jaco_grasp/                     # Geração e filtragem de candidatos de preensão
├── jaco_execution/                 # Máquina de estados e execução segura via MoveIt
├── src/                            # Cinemática analítica DH (parameters.py, dh_classic.py)
└── tests/                          # Suítes de validação (fk, ik, sim, perception, active, grasp, execution)

