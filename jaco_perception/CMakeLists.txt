cmake_minimum_required(VERSION 3.0.2)
project(jaco_perception)
find_package(catkin REQUIRED COMPONENTS rospy sensor_msgs geometry_msgs tf2_ros cv_bridge moveit_commander)
catkin_package()
install(PROGRAMS scripts/coleta_poses_calibracao.py scripts/calibrar_handeye.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
