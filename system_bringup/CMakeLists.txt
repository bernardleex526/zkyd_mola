cmake_minimum_required(VERSION 3.16)
project(system_bringup LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  get_filename_component(ZKYD_MOLA_TEST_WORKSPACE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
  ament_add_pytest_test(test_four_layer_launch test/test_four_layer_launch.py TIMEOUT 30)
  ament_add_pytest_test(test_mapping_launch test/test_mapping_launch.py
    TIMEOUT 60
    ENV
      "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/.."
      "ZKYD_MOLA_WS=${ZKYD_MOLA_TEST_WORKSPACE}"
      "ZKYD_MOLA_RUN_LAUNCH_TESTS=1"
      "ROS_DOMAIN_ID=93"
      "PYTHONDONTWRITEBYTECODE=1"
  )
endif()

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

ament_package()
