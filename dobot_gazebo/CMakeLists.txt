cmake_minimum_required(VERSION 3.8)
project(dobot_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/fk_matrix_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
