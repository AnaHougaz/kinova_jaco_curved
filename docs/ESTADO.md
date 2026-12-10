# ESTADO DO PROJETO — TCC Kinova Jaco (`j2n6s300`)

## 1. Identificação e Restrições de Hardware
- **Projeto:** Seleção Ativa de Vistas com Câmera Eye-in-Hand para Redução de Oclusões na Preensão Robótica (UFBA — Orientador: Prof. André Scolari).
- **Robô:** Kinova Jaco Gen2 `j2n6s300` (6-DOF, punho NÃO esférico -> IK numérico KDL/TRAC-IK; o IK de Pieper do `j2s6s300` não se aplica).
- **Situação atual do hardware:** **Sem acesso ao braço físico no momento.** Todo o desenvolvimento e validação ocorrem exclusivamente em simulação.
  - **Proibido usar sem hardware físico:** `kinova_bringup kinova_robot.launch` e `j2n6s300_moveit_config j2n6s300_demo.launch` (esperam o driver físico em `/j2n6s300_driver/out/joint_state` e falham sem o braço com erro `1015` / `exit code -11`).
- **Frames:** Base `j2n6s300_link_base` | Efetuador `j2n6s300_end_effector` | Câmera `camera_link`.
- **Pose HOME das juntas:** `[3.14, 2.9, 1.3, -2.07, 1.4, 0.0]`.
- **Planning Group (MoveIt):** `arm`.
- **Padrão de calibração:** Tabuleiro 9x6 cantos internos, quadrado de `0.03 m` (centro previsto em `[0.35, -0.15, 0.0]`).
- **Ambiente Docker:** ROS 1 Noetic no container `kinova_hardware` (`/root/catkin_ws`), com bind mount de `~/projects/LaR/kinova_jaco_curved` em `/root/catkin_ws/src/my_workspace`.
- **Tópicos da câmera simulada:** `/camera/color/image_raw`, `/camera/color/camera_info`, `/camera/depth/image_raw`.

## 2. Problema de Namespace e Solução no Modo Fake
- **O problema:** O driver/simulação do Kinova publica o estado das juntas com namespace (`/j2n6s300/joint_states` no Gazebo ou `/j2n6s300_driver/out/joint_state` no robô real), enquanto o MoveIt e o `robot_state_publisher` escutam o tópico global `/joint_states`. No Gazebo, isso exige `remap` ou `relay`.
- **Como o `jaco_perception/launch_demo_fake.launch` contorna isso (sem Gazebo e sem hardware):**
  1. Carrega o `robot_description` via `planning_context.launch`.
  2. Sobe o `move_group_j2n6s300.launch` com `fake_execution=true`, fazendo o MoveIt publicar as juntas simuladas em `/move_group/fake_controller_joint_states`.
  3. Configura o nó `joint_state_publisher` com `source_list: [/move_group/fake_controller_joint_states]`, traduzindo e republicando as juntas no tópico global `/joint_states`.
  4. Sobe o `robot_state_publisher` lendo `/joint_states` para manter a árvore TF ativa.

## 3. Situação do Repositório Git (Preservação)
- **Branch atual:** `feat/hand-eye-calibration` (último commit registrado no Git: `2bc97f0`).
- **Branches observadas:** `main`, `develop`, `feat/hardware-validation`, `feat/hand-eye-calibration`.
- **Regra de preservação:** **NÃO reverter `jaco_sim/` nem `lab_layout.yaml` e NÃO apagar pastas ainda não auditadas.**
  - O script `coleta_poses_calibracao.py` lê diretamente o arquivo atual `jaco_sim/worlds/jaco_lab.world` (modificado em `2026-12-07 20:54`), esperando tags `<model>` com `<pose>`, `<collision>//<size>` e o modelo `mesa_robo`. Reverter esse arquivo quebraria o script.
  - Existem arquivos/pastas no diretório que ainda não foram auditados (`calibrar_handeye.py`, `handeye.yaml`, `jaco_grasp/`, `jaco_active_viewpoint/`, `jaco_execution/`, `PROGRESSO.md`, `GUIA_COMANDOS_FASES_1_A_6.md`) e devem ser inspecionados antes de qualquer decisão.

## 4. Progresso por Fase

### Fase 0 — Ambiente e Cinemática (FK / IK)
- **Status:** CONCLUÍDA E VALIDADA.
- **Resumo:** Container ROS Noetic configurado; cinemática direta (`src/parameters.py`, `src/dh_classic.py`) e inversa numérica (KDL/TRAC-IK) validadas em simulação e no hardware real (`tests/fk/`, `tests/ik/`); modelo URDF/Xacro com RealSense no punho (`jaco_sim/urdf/jaco_with_camera.xacro`).

### Fase 1 — Cena do Laboratório (Gazebo + MoveIt Planning Scene)
- **Status:** IMPLEMENTADA (pendente validação integrada com Gazebo + MoveIt na configuração atual).
- **Arquivos principais:** `lab_layout.yaml`, `jaco_sim/worlds/jaco_lab.world`, `jaco_sim/launch/jaco_lab.launch`, `jaco_sim/launch/jaco_realsense.launch`, `jaco_sim/scripts/gerar_cena.py`, `jaco_sim/scripts/planning_scene_lab.py`, `jaco_sim/scripts/teste_movimento.py`.

### Fase 2 — Calibração Hand-Eye (`feat/hand-eye-calibration`)
- **Status:** EM ANDAMENTO — testada apenas com câmera falsa (`camera_falsa.py`); falta validar no Gazebo com câmera real.
- **Resultado do teste com câmera falsa:**
  - `coleta_poses_calibracao.py` planejou e executou poses sem falhas até a amostra 9 na sessão acompanhada (não vimos a linha final `TOTAL:` naquela execução, portanto não está confirmado se aquela execução específica concluiu a gravação; existe um arquivo `jaco_perception/config/amostras_handeye.json` gravado em `2026-12-07 15:16` com 19 amostras).
  - **Limitação física:** Como `camera_falsa.py` publica uma imagem fixa do tabuleiro 9x6 independente do movimento do braço, o cálculo de hand-eye sobre esses dados **não tem significado físico**. A calibração hand-eye real exige o Gazebo com a câmera no efetuador vendo o tabuleiro de poses distintas (ou o robô real).
- **Arquivos em `jaco_perception/`:**
  - Validados no fluxo fake: `launch_demo_fake.launch`, `scripts/camera_falsa.py`, `scripts/coleta_poses_calibracao.py`, `models/checkerboard_target/`.
  - Pendentes de auditoria (não verificados): `scripts/calibrar_handeye.py`, `config/handeye.yaml`.
- **Próximos passos da Fase 2:**
  1. Verificar se o tabuleiro 9x6 (`checkerboard_target`) já está inserido em `jaco_sim/worlds/jaco_lab.world`.
  2. Subir o Gazebo (`jaco_sim`) + MoveIt (com `use_sim_time=true` e correção do namespace `/j2n6s300/joint_states` -> `/joint_states`).
  3. Rodar `coleta_poses_calibracao.py` usando a câmera simulada real do Gazebo (`/camera/color/image_raw` e `/camera/color/camera_info`) e confirmar a linha `TOTAL:` na saída.
  4. Calcular a matriz $T_{EC}$ (`cv2.calibrateHandEye`) e validar fisicamente a calibração.

### Fases 3 a 7
- **Fase 3 (Percepção RGB-D):** Não validada / aguardando Fase 2.
- **Fase 4 (Estimação de preensão / grasp):** Não validada / aguardando Fase 3.
- **Fase 5 (Seleção ativa de segunda vista):** Não validada / aguardando Fase 4.
- **Fase 6 (Execução integrada e métricas):** Não validada / aguardando Fase 5.
- **Fase 7 (Escrita do TCC e análise estatística):** Não iniciada.

## 5. Glossário
- **Repositório Git:** Pasta vigiada pelo Git que guarda o histórico completo de versões do código.
- **Branch (ramificação):** Linha paralela de trabalho dentro do repositório para desenvolver uma fase sem afetar a branch principal (`main`).
- **Remoto (`origin`):** Apelido padrão do servidor online (GitHub) onde fica a cópia na nuvem do repositório.
- **Commit:** Ponto de salvamento permanente no histórico do Git com uma mensagem descritiva.
- **HEAD:** Ponteiro do Git que indica exatamente em qual commit e branch você está posicionado agora.
- **Namespace (espaço de nomes):** Prefixo colocado nos nomes de tópicos e nós no ROS (ex.: `/j2n6s300/joint_states`) para separar mensagens de um robô específico do tópico global `/joint_states`.
- **Pacote ROS (`package`):** Unidade básica de organização de código no ROS (ex.: `jaco_sim`, `jaco_perception`), contendo scripts, launches e configurações.
- **Arquivo Markdown (`.md`):** Arquivo de texto simples com marcações leves (`#`, `-`, etc.) para documentação.
- **Arquivo YAML (`.yaml`):** Arquivo de configuração legível para humanos usado no ROS para guardar parâmetros (medidas, posições, limites).
- **Launch file (`.launch`):** Arquivo XML que inicia vários nós, parâmetros e o simulador de uma só vez no ROS.
- **Planning Scene (Cena de Planejamento):** Mapa interno de obstáculos do MoveIt usado para calcular trajetórias sem colisão.
