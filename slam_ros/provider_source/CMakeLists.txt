cmake_minimum_required(VERSION 3.16)
project(provider_source VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(slam_core_api CONFIG REQUIRED)
find_package(slam_interfaces REQUIRED)
find_package(slam_ros_api REQUIRED)

add_library(provider_source SHARED
  src/provider_session_gate.cpp
  src/remote_provider_source.cpp
)
add_library(zkyd_mola::provider_source ALIAS provider_source)
target_compile_features(provider_source PUBLIC cxx_std_17)
target_include_directories(provider_source PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(provider_source
  zkyd_mola::slam_core_api
  slam_ros_api::slam_ros_api
)
ament_target_dependencies(provider_source
  builtin_interfaces
  geometry_msgs
  lifecycle_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  slam_interfaces
)

pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(slam_plugin_loader REQUIRED)
  ament_add_gtest(test_provider_source test/test_provider_source.cpp)
  target_compile_features(test_provider_source PRIVATE cxx_std_17)
  target_include_directories(test_provider_source PRIVATE test)
  target_compile_definitions(test_provider_source PRIVATE
    ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/.."
  )
  target_link_libraries(test_provider_source
    provider_source
    slam_plugin_loader::slam_plugin_loader
  )
  ament_target_dependencies(test_provider_source
    builtin_interfaces
    geometry_msgs
    nav_msgs
    pluginlib
    rclcpp
    rclcpp_lifecycle
    sensor_msgs
    slam_interfaces
  )
endif()

install(TARGETS provider_source
  EXPORT provider_sourceTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(FILES plugin_description.yaml
  DESTINATION share/${PROJECT_NAME}
)
ament_export_targets(provider_sourceTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  builtin_interfaces
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  slam_core_api
  slam_interfaces
  slam_ros_api
)
ament_package()
