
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