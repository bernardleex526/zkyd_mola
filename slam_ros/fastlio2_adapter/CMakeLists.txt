cmake_minimum_required(VERSION 3.16)
project(fastlio2_adapter VERSION 0.1.0 LANGUAGES CXX)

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
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(fastlio2_adapter SHARED src/fastlio2_adapter.cpp)
add_library(zkyd_mola::fastlio2_adapter ALIAS fastlio2_adapter)
target_compile_features(fastlio2_adapter PUBLIC cxx_std_17)
target_include_directories(fastlio2_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(fastlio2_adapter
  zkyd_mola::slam_core_api
  slam_ros_api::slam_ros_api
)
ament_target_dependencies(fastlio2_adapter
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  tf2_ros
)

add_executable(lidar_ordering_node src/lidar_ordering_node.cpp)
target_compile_features(lidar_ordering_node PRIVATE cxx_std_17)
target_include_directories(lidar_ordering_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(lidar_ordering_node rclcpp sensor_msgs)

add_library(fastlio2_provider_node SHARED src/fastlio2_provider_node.cpp)
add_library(zkyd_mola::fastlio2_provider_node ALIAS fastlio2_provider_node)
target_compile_features(fastlio2_provider_node PUBLIC cxx_std_17)
target_include_directories(fastlio2_provider_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(fastlio2_provider_node fastlio2_adapter)
ament_target_dependencies(fastlio2_provider_node
  builtin_interfaces
  geometry_msgs
  lifecycle_msgs
  nav_msgs
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  slam_interfaces
  std_msgs
)

add_executable(fastlio2_provider src/fastlio2_provider_main.cpp)
target_compile_features(fastlio2_provider PRIVATE cxx_std_17)
target_link_libraries(fastlio2_provider fastlio2_provider_node)
ament_target_dependencies(fastlio2_provider rclcpp rclcpp_lifecycle)

pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name IN ITEMS
      test_sync
      test_keyframes
      test_covariance
      test_timestamp_reorder
  )
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_compile_features(${test_name} PRIVATE cxx_std_17)
    target_include_directories(${test_name} PRIVATE test)
    target_link_libraries(${test_name} fastlio2_adapter)
    ament_target_dependencies(${test_name}
      geometry_msgs
      nav_msgs
      rclcpp
      sensor_msgs
    )
  endforeach()

  ament_add_gtest(test_fastlio2_provider test/test_fastlio2_provider.cpp)
  target_compile_features(test_fastlio2_provider PRIVATE cxx_std_17)
  target_include_directories(test_fastlio2_provider PRIVATE test)
  target_link_libraries(test_fastlio2_provider
    fastlio2_adapter
    fastlio2_provider_node
  )
  ament_target_dependencies(test_fastlio2_provider
    builtin_interfaces
    geometry_msgs
    lifecycle_msgs
    nav_msgs
    rclcpp
    rclcpp_lifecycle
    sensor_msgs
    slam_interfaces
    std_msgs
    tf2_msgs
  )
endif()

install(TARGETS fastlio2_adapter fastlio2_provider_node
  EXPORT fastlio2_adapterTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(TARGETS lidar_ordering_node fastlio2_provider
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(FILES plugin_description.yaml
  DESTINATION share/${PROJECT_NAME}
)
ament_export_targets(fastlio2_adapterTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  builtin_interfaces
  geometry_msgs
  lifecycle_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  slam_core_api
  slam_interfaces
  slam_ros_api
  std_msgs
  tf2_ros
)
ament_package()
