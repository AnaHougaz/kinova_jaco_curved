============================================================
# TERMINAL 1 — INICIAR DOCKER E GAZEBO
# ============================================================
```bash
xhost +local:docker && docker start -ai kinova_hardware
```
```bash
cd /root/catkin_ws && \
catkin_make && \
source devel/setup.bash && \
roslaunch jaco_sim jaco_realsense.launch
```

# ============================================================
# TERMINAL 2 — MOVEIT + GAZEBO
# ============================================================
```bash
docker exec -it kinova_hardware bash
```bash
```bash
source /opt/ros/noetic/setup.bash && \
source /root/catkin_ws/devel/setup.bash && \
roslaunch j2n6s300_moveit_config j2n6s300_gazebo_demo.launch
```

# ============================================================
# TERMINAL 3 — PLANNING SCENE
# ============================================================
```bash
docker exec -it kinova_hardware bash
```
```bash
source /opt/ros/noetic/setup.bash && \
source /root/catkin_ws/devel/setup.bash && \
rosparam set /use_sim_time true && \
rosrun jaco_sim planning_scene_lab.py
```