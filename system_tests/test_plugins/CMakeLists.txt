cmake_minimum_required(VERSION 3.16)
project(test_plugins VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(slam_core_api CONFIG REQUIRED)
find_package(slam_ros_api REQUIRED)

add_library(test_plugins SHARED src/test_plugins.cpp)
target_compile_features(test_plugins PUBLIC cxx_std_17)
target_link_libraries(test_plugins
  zkyd_mola::slam_core_api
  slam_ros_api::slam_ros_api
)
ament_target_dependencies(test_plugins pluginlib)

pluginlib_export_plugin_description_file(slam_core_api plugins.xml)
pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)

install(TARGETS test_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY metadata/ DESTINATION share/${PROJECT_NAME}/metadata)
ament_package()
