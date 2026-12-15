
# TERMINAL 1 — INICIAR DOCKER E GAZEBO

```bash
xhost +local:docker && docker start -ai kinova_hardware
```
```bash
cd /root/catkin_ws && \
catkin_make && \
source devel/setup.bash && \
roslaunch jaco_sim jaco_realsense.launch
```

# TERMINAL 2 — MOVEIT + GAZEBO

```bash
docker exec -it kinova_hardware bash
source /opt/ros/noetic/setup.bash && \
source /root/catkin_ws/devel/setup.bash && \
roslaunch j2n6s300_moveit_config j2n6s300_gazebo_demo.launch
```

# TERMINAL 3 — PLANNING SCENE

```bash
docker exec -it kinova_hardware bash
source /opt/ros/noetic/setup.bash && \
source /root/catkin_ws/devel/setup.bash && \
rosparam set /use_sim_time true && \
rosrun jaco_sim planning_scene_lab.py
```

## No gazebo
```bash
source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash
rosrun jaco_sim sync_gazebo_lab.py
rosrun jaco_sim check_lab.py
```

# Percerpção ativa

```bash
cd /root/catkin_ws/src/my_workspace/med_detector
python3 -m py_compile core/gazebo_nbv_node.py && \
PYTHONPATH="$PYTHONPATH:.:core" python3 core/gazebo_nbv_node.py joint_states:=/j2n6s300/joint_states 2>&1 | tee /tmp/etapa_pos_camera_fix.log
```

**Suba de novo, nesta ordem:**

| Terminal | Comando                                                                                                                        |
| -------- | ------------------------------------------------------------------------------------------------------------------------------ |
| 1        | `roslaunch jaco_sim jaco_realsense.launch`                                                                                     |
| 2        | `roslaunch j2n6s300_moveit_config j2n6s300_gazebo_demo.launch` (espere "You can start planning now!")                          |
| 3        | `rosrun jaco_sim sync_gazebo_lab.py && rosrun jaco_sim planning_scene_lab.py`, depois ative o `.venv_docker` e rode o pipeline |
**Antes de rodar, recoloque a caixa no lugar.** Ela foi deslocada e inclinada na tentativa anterior: foi detectada em `(-0.304, -0.163)`, com a normal da tampa inclinada (`[-0.48, -0.31, 0.82]`).

## Terminal 3
## de lado
```bash
rosrun jaco_sim sync_gazebo_lab.py lado && rosrun jaco_sim planning_scene_lab.py lado
```
## de cima
```bash
rosrun jaco_sim sync_gazebo_lab.py cima && rosrun jaco_sim planning_scene_lab.py lado
```


```bash
PYTHONUNBUFFERED=1 PYTHONPATH="$PYTHONPATH:.:core" stdbuf -oL -eL python3 -u core/gazebo_nbv_node.py \
  joint_states:=/j2n6s300/joint_states --episodes 5 2>&1 | tee /tmp/loop_cima.log
```


## ativar o venv_docker
```bash
cd /root/catkin_ws/src/my_workspace/med_detector && source .venv_docker/bin/activate
```
## Como ficam as várias caixas

Seguir uma caixa específica já é a base. Falta:

1. **Cena de teste:** o micofenolato e 2 ou 3 caixas de outros remédios, uma delas tapando parte do rótulo.
2. **Mapa de caixas:** varrer a bancada toda, sem parar na primeira, e guardar posição, leitura e confiança de cada uma.
3. **Busca pelo nome:** `--alvo MICOFENOLATO` inspeciona as candidatas e só pega a certa.
4. **NBV com oclusão:** preferir as vistas em que nenhuma outra caixa fica entre a câmera e o rótulo. **Essa pode ser a grande contribuição do TCC.**
5. **Pega segura:** tratar as vizinhas como obstáculos e não pegar se os dedos não couberem