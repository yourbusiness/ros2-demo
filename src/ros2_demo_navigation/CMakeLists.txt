cmake_minimum_required(VERSION 3.16)
project(ros2_demo_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
