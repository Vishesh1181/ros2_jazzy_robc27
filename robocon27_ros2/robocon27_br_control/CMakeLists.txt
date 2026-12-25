cmake_minimum_required(VERSION 3.8)
project(robocon27_br_control)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
