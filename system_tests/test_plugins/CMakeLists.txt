cmake_minimum_required(VERSION 3.16)
project(test_plugins VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(slam_core_api CONFIG REQUIRED)
find_package(slam_ros_api REQUIRED)

add_library(test_plugins SHARED src/test_plugins.cpp)
add_library(test_plugins::test_plugins ALIAS test_plugins)
target_compile_features(test_plugins PUBLIC cxx_std_17)
target_include_directories(test_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(test_plugins
  zkyd_mola::slam_core_api
  slam_ros_api::slam_ros_api
)
ament_target_dependencies(test_plugins pluginlib rclcpp_lifecycle)

pluginlib_export_plugin_description_file(slam_core_api plugins.xml)
pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)

install(TARGETS test_plugins
  EXPORT test_pluginsTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY metadata/ DESTINATION share/${PROJECT_NAME}/metadata)
ament_export_targets(test_pluginsTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(pluginlib rclcpp_lifecycle slam_core_api slam_ros_api)
ament_package()
