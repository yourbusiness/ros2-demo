cmake_minimum_required(VERSION 3.16)
project(ros2_demo_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY robots config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_model_descriptions test/test_model_descriptions.py)
endif()

ament_package()
