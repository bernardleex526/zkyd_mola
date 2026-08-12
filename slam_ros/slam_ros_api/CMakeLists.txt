cmake_minimum_required(VERSION 3.16)
project(slam_ros_api VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(slam_core_api CONFIG REQUIRED)

add_library(slam_ros_api INTERFACE)
add_library(zkyd_mola::slam_ros_api ALIAS slam_ros_api)
target_compile_features(slam_ros_api INTERFACE cxx_std_17)
target_include_directories(slam_ros_api INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_ros_api INTERFACE zkyd_mola::slam_core_api)

install(TARGETS slam_ros_api EXPORT slam_ros_apiTargets)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(slam_ros_apiTargets)
ament_export_dependencies(slam_core_api)
ament_package()
