cmake_minimum_required(VERSION 3.16)
project(slam_plugin_loader VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(slam_core_api CONFIG REQUIRED)
find_package(slam_ros_api REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(slam_plugin_loader SHARED
  src/plugin_metadata.cpp
)
add_library(zkyd_mola::slam_plugin_loader ALIAS slam_plugin_loader)
target_compile_features(slam_plugin_loader PUBLIC cxx_std_17)
target_include_directories(slam_plugin_loader PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_plugin_loader PUBLIC
  zkyd_mola::slam_core_api
  yaml-cpp
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plugin_metadata
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/plugin_loader/test_plugin_metadata.cpp
  )
  target_compile_features(test_plugin_metadata PRIVATE cxx_std_17)
  target_link_libraries(test_plugin_metadata
    slam_plugin_loader
    zkyd_mola::slam_core_api
    slam_ros_api::slam_ros_api
    yaml-cpp
  )
endif()

install(TARGETS slam_plugin_loader
  EXPORT slam_plugin_loaderTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(slam_plugin_loaderTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(slam_core_api yaml-cpp)
ament_package()
