# PROGRESSO DO PROJETO

## Status das Fases
- Fase 0 (`main`): validada
- Fase 1 (`feat/lab-scene`): entregue e revisada (aguardando validação no Gazebo/MoveIt)
- Fase 2 (`feat/hand-eye-calibration`): entregue e revisada (aguardando validação no Gazebo)
- Fase 3 (`feat/rgbd-perception`): entregue e revisada (aguardando validação no Gazebo)
- Fase 4 (`feat/grasp-estimation`): entregue e revisada (aguardando validação)
- Fase 5 (`feat/active-viewpoint`): entregue e revisada (aguardando validação)
- Fase 6 (`feat/grasp-execution`): entregue e revisada (aguardando validação)
- Fase 7 (`docs/tcc-writing`): não iniciada

## Correções Técnicas Aplicadas na Revisão (Fases 1 a 6)
- Reconstruídos os 12 arquivos XML (`.launch` e `package.xml`) que estavam corrompidos/vazios.
- `lab_layout.yaml` e `gerar_cena.py`: deslocado `computador_monitor` para `y = -0.58 m` (eliminando sobreposição com o tabuleiro 9x6), deslocado `ground_plane` do Gazebo para `z = -0.80 m` (evitando z-fighting) e aplicada folga de `-0.008 m` em Z de `mesa_robo` na PlanningScene do MoveIt.
- `teste_movimento.py`: fixado estado inicial na pose HOME, adicionada verificação via `/check_state_validity` e trava contra execução com driver físico sem `--real`.
- `coleta_poses_calibracao.py`: corrigida convenção óptica em `look_at`, adicionada conversão `T_base_cam -> T_base_ee` antes de comandar o MoveIt e shape `(3, 1)` para compatibilidade com OpenCV 4.2.
- `grasp_estimator_node.py` e `active_viewpoint_node.py`: corrigidos acessos de contrato para `ObjetoDetectado.msg` (`pose_base`, `dimensoes_m`, `id_objeto`).
- `active_viewpoint_node.py`: corrigida convenção óptica em `look_at_quaternion` e adicionada checagem de linha de visada (ray-AABB) contra obstáculos da cena.
- `execution.yaml` e `grasp_executor_node.py`: restaurados limites de segurança (`velocity_scaling <= 0.1`, `acceleration_scaling <= 0.1`), pose HOME `[3.14, 2.9, 1.3, -2.07, 1.4, 0.0]`, trava `--real` e conversão `camera_pose -> ee_pose` via `handeye.yaml`.

## Pendências TODO_MEDIR / TODO_RESULTADO
- `TODO_MEDIR`: dimensões e posições reais dos obstáculos do laboratório (`lab_layout.yaml`), faixas HSV sob iluminação real (`perception.yaml`), altura da mesa (`grasp.yaml`), distância ótima da câmera (`viewpoint.yaml`), limites articulares dos dedos e zona de descarte (`execution.yaml`).
- `TODO_RESULTADO`: executar calibração hand-eye (`handeye.yaml`), erro 3D de percepção, taxa de sucesso de preensão e comparação controlada vista única vs. ativa.

## Próximo Passo
- Validar Fases 1 a 6 no container (`catkin_make`, `pytest`, `sim_fake.launch` e Gazebo) e avançar para experimentos estatísticos e Fase 7 (`docs/tcc-writing`).
