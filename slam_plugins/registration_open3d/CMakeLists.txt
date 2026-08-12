cmake_minimum_required(VERSION 3.16)

set(ZKYD_BUILDING_AMENT_PACKAGE OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(registration_open3d VERSION 0.1.0 LANGUAGES CXX)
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
find_package(Open3D 0.14.1 REQUIRED)

add_library(registration_open3d SHARED src/open3d_gicp_registration.cpp)
add_library(zkyd_mola::registration_open3d ALIAS registration_open3d)
target_compile_features(registration_open3d PUBLIC cxx_std_17)
target_include_directories(registration_open3d PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(registration_open3d ${ZKYD_CORE_TARGET} Open3D::Open3D)

if(ZKYD_BUILDING_AMENT_PACKAGE)
  target_compile_definitions(registration_open3d PRIVATE
    ZKYD_ENABLE_PLUGINLIB_EXPORT)
  ament_target_dependencies(registration_open3d pluginlib)
  pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)
  install(TARGETS registration_open3d
    EXPORT registration_open3dTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
  )
  install(DIRECTORY include/ DESTINATION include)
  install(FILES plugin_description.yaml DESTINATION share/${PROJECT_NAME})
  ament_export_targets(registration_open3dTargets HAS_LIBRARY_TARGET)
  ament_export_dependencies(pluginlib slam_core_api Open3D)
  ament_package()
endif()
