xhost +local:docker && docker start -ai kinova_hardware 


cd /root/catkin_ws && catkin_make && source devel/setup.bash && roslaunch jaco_sim jaco_realsense.launch


terminal 2:
docker exec -it kinova_hardware bash

source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash && roslaunch j2n6s300_moveit_config j2n6s300_gazebo_demo.launch

terminal 3
docker exec -it kinova_hardware bash

source /opt/ros/noetic/setup.bash && source /root/catkin_ws/devel/setup.bash && rosparam set /use_sim_time true && rosrun jaco_sim planning_scene_lab.py

