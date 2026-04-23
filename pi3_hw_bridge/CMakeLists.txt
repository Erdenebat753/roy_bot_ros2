cmake_minimum_required(VERSION 3.8)
project(pi3_hw_bridge)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/pi3_bridge_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
