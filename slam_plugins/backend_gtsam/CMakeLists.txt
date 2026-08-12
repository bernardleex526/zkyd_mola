cmake_minimum_required(VERSION 3.16)

set(ZKYD_BUILDING_AMENT_PACKAGE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(backend_gtsam VERSION 0.1.0 LANGUAGES CXX)
  set(ZKYD_BUILDING_AMENT_PACKAGE ON)
  find_package(ament_cmake REQUIRED)
  find_package(pluginlib REQUIRED)
endif()

if(TARGET slam_core_api)
  set(ZKYD_CORE_TARGET slam_core_api)
else()
  find_package(slam_core_api CONFIG REQUIRED)
  set(ZKYD_CORE_TARGET zkyd_mola::slam_core_api)
endif()
find_package(GTSAM REQUIRED)

add_library(backend_gtsam SHARED src/gtsam_backend.cpp)
add_library(zkyd_mola::backend_gtsam ALIAS backend_gtsam)
target_compile_features(backend_gtsam PUBLIC cxx_std_17)
target_include_directories(backend_gtsam PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(backend_gtsam ${ZKYD_CORE_TARGET} gtsam)

if(ZKYD_BUILDING_AMENT_PACKAGE)
  target_compile_definitions(backend_gtsam PRIVATE ZKYD_ENABLE_PLUGINLIB_EXPORT)
  ament_target_dependencies(backend_gtsam pluginlib)
  pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)
  install(TARGETS backend_gtsam
    EXPORT backend_gtsamTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
  )
  install(DIRECTORY include/ DESTINATION include)
  install(FILES plugin_description.yaml DESTINATION share/${PROJECT_NAME})
  ament_export_targets(backend_gtsamTargets HAS_LIBRARY_TARGET)
  ament_export_dependencies(pluginlib slam_core_api GTSAM)
  ament_package()
endif()
