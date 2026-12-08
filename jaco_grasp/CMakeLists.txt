cmake_minimum_required(VERSION 3.0.2)
project(jaco_grasp)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  visualization_msgs
  message_generation
  jaco_perception
)

add_message_files(
  FILES
  GraspCandidato.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS
    rospy
    std_msgs
    geometry_msgs
    visualization_msgs
    message_runtime
    jaco_perception
)

catkin_install_python(PROGRAMS
  scripts/grasp_estimator_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
