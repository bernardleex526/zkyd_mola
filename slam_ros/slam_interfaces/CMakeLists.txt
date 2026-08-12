cmake_minimum_required(VERSION 3.16)
project(slam_interfaces VERSION 0.1.0 LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SystemStatus.msg"
  "srv/LoadMap.srv"
  "srv/ResetSession.srv"
  "srv/SaveMap.srv"
  DEPENDENCIES std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_interfaces
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros/test_interfaces.py
    TIMEOUT 60
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
