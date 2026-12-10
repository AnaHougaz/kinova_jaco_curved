cmake_minimum_required(VERSION 3.0.2)
project(jaco_active_viewpoint)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  tf2_ros
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/gerar_textura_caixa.py
  scripts/ocr_validator.py
  scripts/nbv_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
