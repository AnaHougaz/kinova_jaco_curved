cmake_minimum_required(VERSION 3.0.2)
project(jaco_execution)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  std_srvs
  geometry_msgs
  jaco_grasp
  jaco_active_viewpoint
)

catkin_package(
  CATKIN_DEPENDS
    rospy
    std_msgs
    std_srvs
    geometry_msgs
    jaco_grasp
    jaco_active_viewpoint
)

catkin_install_python(PROGRAMS
  scripts/grasp_executor_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
