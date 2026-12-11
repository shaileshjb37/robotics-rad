cmake_minimum_required(VERSION 3.8)
project(robotics_rad)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/gripper_iodd_node
  scripts/vision_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()