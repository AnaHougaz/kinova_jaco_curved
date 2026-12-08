cmake_minimum_required(VERSION 3.0.2)
project(jaco_active_viewpoint)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  visualization_msgs
  message_generation
  jaco_perception
  jaco_grasp
)

add_message_files(
  FILES
  ViewpointCandidato.msg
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
    jaco_grasp
)

catkin_install_python(PROGRAMS
  scripts/active_viewpoint_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
