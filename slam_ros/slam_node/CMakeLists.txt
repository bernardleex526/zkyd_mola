cmake_minimum_required(VERSION 3.16)
project(slam_node VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(slam_interfaces REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(slam_core_api CONFIG REQUIRED)
find_package(slam_engine CONFIG REQUIRED)
find_package(slam_plugin_loader REQUIRED)
find_package(slam_ros_api REQUIRED)

add_library(slam_node_lib SHARED
  src/diagnostics_publisher.cpp
  src/health_snapshot.cpp
  src/map_io.cpp
  src/output_publishers.cpp
  src/provider_contract.cpp
  src/ros_conversions.cpp
  src/slam_lifecycle_node.cpp
  src/tf_publisher.cpp
)
add_library(zkyd_mola::slam_node_lib ALIAS slam_node_lib)
target_compile_features(slam_node_lib PUBLIC cxx_std_17)
target_include_directories(slam_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_node_lib
  nlohmann_json::nlohmann_json
  OpenSSL::Crypto
  yaml-cpp
  zkyd_mola::slam_core_api
  zkyd_mola::slam_engine
  slam_plugin_loader::slam_plugin_loader
  slam_ros_api::slam_ros_api
)
ament_target_dependencies(slam_node_lib
  ament_index_cpp
  diagnostic_msgs
  geometry_msgs
  lifecycle_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  slam_interfaces
  tf2_msgs
  tf2_ros
  visualization_msgs
)

add_executable(slam_node src/main.cpp)
target_compile_features(slam_node PRIVATE cxx_std_17)
target_link_libraries(slam_node slam_node_lib)
ament_target_dependencies(slam_node rclcpp rclcpp_lifecycle)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(test_plugins REQUIRED)

  ament_add_gtest(test_lifecycle test/test_lifecycle.cpp)
  target_compile_features(test_lifecycle PRIVATE cxx_std_17)
  target_compile_definitions(test_lifecycle PRIVATE
    ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )
  target_link_libraries(test_lifecycle
    slam_node_lib
    test_plugins::test_plugins
  )
  ament_target_dependencies(test_lifecycle
    lifecycle_msgs
    rclcpp
    rclcpp_lifecycle
  )

  ament_add_gtest(test_provider_contract test/test_provider_contract.cpp)
  target_compile_features(test_provider_contract PRIVATE cxx_std_17)
  target_compile_definitions(test_provider_contract PRIVATE
    ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )
  target_link_libraries(test_provider_contract
    slam_node_lib
    test_plugins::test_plugins
  )
  ament_target_dependencies(test_provider_contract
    lifecycle_msgs
    rclcpp
    rclcpp_lifecycle
    slam_interfaces
  )

  ament_add_gtest(test_ros_conversions test/test_ros_conversions.cpp)
  target_compile_features(test_ros_conversions PRIVATE cxx_std_17)
  target_link_libraries(test_ros_conversions slam_node_lib)
  ament_target_dependencies(test_ros_conversions
    geometry_msgs
    nav_msgs
    rclcpp
    sensor_msgs
  )

  ament_add_gtest(test_output_publishers test/test_output_publishers.cpp)
  target_compile_features(test_output_publishers PRIVATE cxx_std_17)
  target_link_libraries(test_output_publishers slam_node_lib)
  ament_target_dependencies(test_output_publishers
    diagnostic_msgs
    geometry_msgs
    nav_msgs
    rclcpp
    rclcpp_lifecycle
    sensor_msgs
    slam_interfaces
    tf2_msgs
  )

  ament_add_gtest(test_health_snapshot test/test_health_snapshot.cpp)
  target_compile_features(test_health_snapshot PRIVATE cxx_std_17)
  target_link_libraries(test_health_snapshot slam_node_lib)
  ament_target_dependencies(test_health_snapshot
    lifecycle_msgs
  )

  ament_add_gtest(test_map_io test/test_map_io.cpp)
  target_compile_features(test_map_io PRIVATE cxx_std_17)
  target_link_libraries(test_map_io slam_node_lib)

  ament_add_pytest_test(test_tf_authority
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros/test_tf_authority.py
    TIMEOUT 60
  )

  add_launch_test(
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros/test_tf_authority_launch.py
    TARGET test_tf_authority_launch
    TIMEOUT 150
    ENV
      "ROS_DOMAIN_ID=93"
      "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
    APPEND_ENV
      "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros"
  )

  add_launch_test(
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros/test_extrinsic_launch.py
    TARGET test_extrinsic_launch TIMEOUT 90
    ENV "ROS_DOMAIN_ID=67" "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros"
  )

  add_launch_test(test/test_lifecycle_launch.py
    TARGET test_lifecycle_launch
    TIMEOUT 90
    ENV
      "ROS_DOMAIN_ID=87"
      "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )

  add_launch_test(test/test_outputs_launch.py
    TARGET test_outputs_launch
    TIMEOUT 90
    ENV
      "ROS_DOMAIN_ID=89"
      "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )

  add_launch_test(test/test_map_services_launch.py
    TARGET test_map_services_launch
    TIMEOUT 120
    ENV
      "ROS_DOMAIN_ID=91"
      "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )

  add_launch_test(
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros/test_geometric_loop_launch.py
    TARGET test_geometric_loop_launch
    TIMEOUT 120
    ENV
      "ROS_DOMAIN_ID=95"
      "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )

  add_launch_test(
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros/test_map_authority_launch.py
    TARGET test_map_authority_launch
    TIMEOUT 120
    ENV
      "ROS_DOMAIN_ID=96"
      "ZKYD_MOLA_SOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
    APPEND_ENV
      "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/ros"
  )
endif()

install(TARGETS slam_node_lib slam_node
  EXPORT slam_nodeTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(FILES ../../config/slam/mapping.yaml
  DESTINATION share/${PROJECT_NAME}/config
)
ament_export_targets(slam_nodeTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ament_index_cpp
  diagnostic_msgs
  geometry_msgs
  lifecycle_msgs
  nav_msgs
  nlohmann_json
  OpenSSL
  rcl_interfaces
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  slam_interfaces
  tf2_msgs
  tf2_ros
  visualization_msgs
  yaml-cpp
  slam_core_api
  slam_engine
  slam_plugin_loader
  slam_ros_api
)
ament_package()
