# Kinova Jaco — Percepção ativa para preensão (TCC)

Trabalho de Conclusão de Curso em Engenharia de Controle e Automação (UFBA), orientado pelo Prof. André Scolari.

**Proposta (Opção C — planejamento ativo de vistas):** com uma câmera RGB-D montada no punho do Kinova Jaco (`j2n6s300`, configuração *eye-in-hand*), selecionar uma segunda vista da câmera reduz as falhas de preensão causadas por oclusões (do próprio braço ou de obstáculos do laboratório) em comparação com uma câmera parada?

**Metodologia:** implementar e validar cada etapa em simulação (Gazebo + MoveIt + RealSense simulada) e só depois testar no robô real. Comparação controlada entre vista única e estratégia de vistas ativas, com métricas de taxa de sucesso de preensão, número de vistas, distância percorrida pela câmera, tempo de ciclo e taxa de vistas válidas.

**Referências principais:** Active Grasp (IROS 2022), Multi-View Picking (ICRA 2019), VGN (CoRL 2020), GG-CNN (RSS 2018 / IJRR 2020), easy_handeye.

## Roadmap

| Fase | Branch | Entrega | Arquivos a criar |
|---|---|---|---|
| 0 — Ambiente e cinemática ✅ | `main` | Container ROS Noetic, FK/DH validado, IK numérico (IKFast), pose HOME, câmera no Gazebo | `Dockerfile`, `jaco_sim/launch/jaco_realsense.launch`, `jaco_sim/urdf/jaco_with_camera.xacro`, `tests/fk/fk_dh_vs_tf.py`, `tests/ik/ik_kdl_vs_fk.py` |
| 1 — Cena do laboratório 🟡 | `feat/lab-scene` | Cena de obstáculos (parede, impressora 3D, computador) no Gazebo e na planning scene do MoveIt, com medidas reais do lab | `lab_layout.yaml`, `jaco_sim/scripts/gerar_cena.py`, `jaco_sim/worlds/jaco_lab.world`, `jaco_sim/launch/jaco_lab.launch`, `jaco_sim/scripts/planning_scene_lab.py`, `jaco_sim/scripts/teste_movimento.py`, `docs/roteiro-medicao-lab.md` |
| 2 — Calibração hand-eye | `feat/hand-eye-calibration` | Transformação câmera→efetuador (T_EC) estimada em simulação e no robô real; alvos conhecidos localizados no referencial da base | `jaco_perception/package.xml`, `jaco_perception/launch/handeye_calibration.launch`, `jaco_perception/config/handeye.yaml`, `jaco_perception/scripts/coleta_poses_calibracao.py`, `tests/perception/test_handeye.py` |
| 3 — Percepção RGB-D | `feat/rgbd-perception` | Segmentação do objeto, estimativa de pose 3D no referencial da base e métrica de visibilidade (visível / parcialmente ocluso / perdido) | `jaco_perception/scripts/deteccao_objeto.py`, `jaco_perception/scripts/estimativa_pose.py`, `jaco_perception/scripts/visibilidade.py`, `jaco_perception/msg/ObjetoDetectado.msg`, `jaco_perception/launch/percepcao.launch`, `tests/perception/test_deteccao.py` |
| 4 — Estimação de preensão (vista única) | `feat/grasp-estimation` | Baseline: preensão estimada de uma única vista, pré-preensão alcançável e sem colisão no MoveIt | `jaco_grasp/package.xml`, `jaco_grasp/scripts/estimativa_grasp.py`, `jaco_grasp/scripts/pre_grasp.py`, `jaco_grasp/config/grasp.yaml`, `jaco_grasp/launch/grasp.launch`, `tests/grasp/test_estimativa.py` |
| 5 — Percepção ativa (multi-view) | `feat/active-viewpoint` | Política de próxima vista: laço mover → observar → reavaliar visibilidade até recuperar o objeto, respeitando a planning scene | `jaco_active_perception/package.xml`, `jaco_active_perception/scripts/next_best_view.py`, `jaco_active_perception/scripts/laco_percepcao_ativa.py`, `jaco_active_perception/config/viewpoints.yaml`, `jaco_active_perception/launch/percepcao_ativa.launch`, `tests/active/test_laco.py` |
| 6 — Execução e experimentos | `feat/grasp-execution` | Ciclos completos de preensão em simulação e no robô real; comparação vista única × multi-view com métricas registradas | `jaco_grasp/scripts/executar_grasp.py`, `jaco_grasp/scripts/registrar_experimento.py`, `experiments/protocolo.md`, `experiments/cenarios.yaml`, `experiments/analise_resultados.py` |
| 7 — Escrita e defesa | `docs/tcc-writing` | Texto do TCC, tabelas e gráficos dos experimentos, vídeos de demonstração e apresentação | `docs/tcc/capitulos/`, `docs/tcc/figuras/`, `docs/apresentacao-defesa.md` |

## Fluxo de trabalho

- Uma branch por fase, a partir da anterior validada; merge na `main` após a entrega demonstrada em simulação (log + confirmação visual/funcional).
- Validação em simulação segue o fluxo dos 4 terminais no container `kinova_hardware`: T1 Gazebo (`jaco_realsense.launch`), T2 MoveIt/RViz, T3 planning scene, T4 teste — todos abertos; `rosparam set /use_sim_time true` nos terminais de teste.
- Testes no robô real: ROS nativo no laboratório, `kinova_bringup` com `kinova_robotType:=j2n6s300`, sempre com botão de emergência acessível.

## Ambiente

- ROS 1 Noetic em Docker (container `kinova_hardware`, workspace `/root/catkin_ws`, repo montado em `src/my_workspace`).
- Simulação: Gazebo + MoveIt (IKFast) + RealSense simulada (`/camera/color/image_raw`, `/camera/depth/image_raw`).
- Hardware: Kinova Jaco `j2n6s300` (punho não esférico — IK numérico; o IK de Pieper do modelo `j2s6s300` não se aplica).
