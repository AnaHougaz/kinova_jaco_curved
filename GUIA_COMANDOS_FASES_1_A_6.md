# Guia de Build, Testes e Validação (Fases 1 a 6)

> **Convenção:** comandos marcados com `[HOST]` rodam na máquina local; comandos marcados com `[CONTAINER]` rodam dentro do container `kinova_hardware`.

---

## 0. Preparação e Build Inicial `[CONTAINER]`

Extraia o conteúdo de `my_workspace/` dentro de `/root/catkin_ws/src/my_workspace/` (preservando os arquivos da Fase 0 já existentes em `jaco_sim/urdf/`, `jaco_sim/launch/jaco_realsense.launch`, `tests/fk/`, `tests/ik/`).

```bash
cd /root/catkin_ws
chmod +x src/my_workspace/jaco_sim/scripts/*.py \
         src/my_workspace/jaco_perception/scripts/*.py \
         src/my_workspace/jaco_grasp/scripts/*.py \
         src/my_workspace/jaco_active_viewpoint/scripts/*.py \
         src/my_workspace/jaco_execution/scripts/*.py

# Regenera jaco_lab.world e planning_scene_lab.yaml a partir de lab_layout.yaml
python3 src/my_workspace/jaco_sim/scripts/gerar_cena.py

# Compila todo o workspace
catkin_make
source devel/setup.bash

# Roda todos os testes automatizados (sem precisar do ROS rodando)
pytest src/my_workspace/tests/sim \
       src/my_workspace/tests/perception \
       src/my_workspace/tests/grasp \
       src/my_workspace/tests/active \
       src/my_workspace/tests/execution -v
```

---

## 1. Fase 1 (`feat/lab-scene`) `[CONTAINER]`

### Validação rápida sem Gazebo (`sim_fake.launch`)
* **T1:** `roslaunch jaco_sim sim_fake.launch rviz:=true`
* **T2:** `python3 /root/catkin_ws/src/my_workspace/jaco_sim/scripts/teste_movimento.py`

### Validação com Gazebo (4 terminais)
* **T1 (Gazebo):** `roslaunch jaco_sim jaco_lab.launch`
* **T2 (MoveIt):** `rosparam set /use_sim_time true && roslaunch j2n6s300_moveit_config j2n6s300_virtual_robot_demo.launch`
* **T3 (Planning Scene):** `rosparam set /use_sim_time true && python3 /root/catkin_ws/src/my_workspace/jaco_sim/scripts/planning_scene_lab.py --manter-vivo`
* **T4 (Teste):** `rosparam set /use_sim_time true && python3 /root/catkin_ws/src/my_workspace/jaco_sim/scripts/teste_movimento.py`

---

## 2. Fase 2 (`feat/hand-eye-calibration`) `[CONTAINER]`

### Teste rápido do pipeline sintético (`--fake`)
```bash
python3 /root/catkin_ws/src/my_workspace/jaco_perception/scripts/coleta_poses_calibracao.py --fake
```

### Coleta no Gazebo (com T1 Gazebo, T2 MoveIt e T3 Planning Scene ativos)
* **T4:** `rosparam set /use_sim_time true && roslaunch jaco_perception handeye_calibration.launch modo:=gazebo num_poses:=16`

---

## 3. Fase 3 (`feat/rgbd-perception`) `[CONTAINER]`

* Verifique a mensagem compilada: `rosmsg show jaco_perception/ObjetoDetectado`
* Com Gazebo + MoveIt rodando:
  * **T3:** `rosparam set /use_sim_time true && roslaunch jaco_perception rgbd_perception.launch`
  * **T4:** `rostopic echo /jaco_perception/objeto_detectado`

---

## 4. Fases 4, 5 e 6 (`grasp`, `active_viewpoint` e `execution`) `[CONTAINER]`

### Teste da máquina de estados em `dry_run` (sem Gazebo/MoveIt)
* **T1:** `roslaunch jaco_execution full_pipeline.launch dry_run:=true`
* **T2 (disparar ciclo após publicar objeto em `/jaco_perception/objeto_detectado`):**
  ```bash
  rosservice call /jaco_execution/executar_ciclo "{}"
  ```
* **T3 (monitorar estados):**
  ```bash
  rostopic echo /jaco_execution/estado
  ```

### Execução integrada no Gazebo
* Com Gazebo + MoveIt + Planning Scene ativos:
  * **T4:** `rosparam set /use_sim_time true && roslaunch jaco_execution full_pipeline.launch dry_run:=false with_perception:=true`
  * **T5:** `rosparam set /use_sim_time true && rosservice call /jaco_execution/executar_ciclo "{}"`
