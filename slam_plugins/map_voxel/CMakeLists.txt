cmake_minimum_required(VERSION 3.16)

set(ZKYD_BUILDING_AMENT_PACKAGE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(map_voxel VERSION 0.1.0 LANGUAGES CXX)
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

add_library(map_voxel SHARED src/voxel_global_map.cpp)
add_library(zkyd_mola::map_voxel ALIAS map_voxel)
target_compile_features(map_voxel PUBLIC cxx_std_17)
target_include_directories(map_voxel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(map_voxel ${ZKYD_CORE_TARGET})

if(ZKYD_BUILDING_AMENT_PACKAGE)
  target_compile_definitions(map_voxel PRIVATE ZKYD_ENABLE_PLUGINLIB_EXPORT)
  ament_target_dependencies(map_voxel pluginlib)
  pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)
  install(TARGETS map_voxel
    EXPORT map_voxelTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
  )
  install(DIRECTORY include/ DESTINATION include)
  install(FILES plugin_description.yaml DESTINATION share/${PROJECT_NAME})
  ament_export_targets(map_voxelTargets HAS_LIBRARY_TARGET)
  ament_export_dependencies(pluginlib slam_core_api)
  ament_package()
endif()
