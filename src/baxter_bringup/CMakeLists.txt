cmake_minimum_required(VERSION 3.22)
project(baxter_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_robot_launch test/test_robot_launch.py)
endif()

ament_package()
