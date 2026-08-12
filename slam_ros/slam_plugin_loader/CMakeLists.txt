cmake_minimum_required(VERSION 3.16)
project(slam_plugin_loader VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(slam_core_api CONFIG REQUIRED)
find_package(slam_engine CONFIG REQUIRED)
find_package(slam_ros_api REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(slam_plugin_loader SHARED
  src/plugin_config.cpp
  src/plugin_metadata.cpp
  src/plugin_set_loader.cpp
)
add_library(zkyd_mola::slam_plugin_loader ALIAS slam_plugin_loader)
target_compile_features(slam_plugin_loader PUBLIC cxx_std_17)
target_include_directories(slam_plugin_loader PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_plugin_loader
  zkyd_mola::slam_core_api
  zkyd_mola::slam_engine
  slam_ros_api::slam_ros_api
  yaml-cpp
)
ament_target_dependencies(slam_plugin_loader pluginlib)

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

  find_package(test_plugins REQUIRED)
  find_package(fastlio2_adapter REQUIRED)
  find_package(backend_gtsam REQUIRED)
  find_package(detector_scancontext REQUIRED)
  find_package(registration_open3d REQUIRED)
  find_package(map_voxel REQUIRED)
  find_package(projection_occupancy REQUIRED)
  ament_add_gtest(test_typed_loaders
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/plugin_loader/test_typed_loaders.cpp
  )
  target_compile_features(test_typed_loaders PRIVATE cxx_std_17)
  target_compile_definitions(test_typed_loaders PRIVATE
    ZKYD_TEST_PLUGIN_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/test_plugins"
  )
  target_link_libraries(test_typed_loaders
    slam_plugin_loader
    zkyd_mola::slam_core_api
    zkyd_mola::slam_engine
    slam_ros_api::slam_ros_api
  )
  ament_target_dependencies(test_typed_loaders pluginlib)

  ament_add_gtest(test_real_plugins
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/plugin_loader/test_real_plugins.cpp
  )
  target_compile_features(test_real_plugins PRIVATE cxx_std_17)
  target_compile_definitions(test_real_plugins PRIVATE
    ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )
  target_link_libraries(test_real_plugins
    slam_plugin_loader
    zkyd_mola::slam_core_api
  )
  ament_target_dependencies(test_real_plugins pluginlib)

  ament_add_gtest(test_config_switch
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/plugin_loader/test_config_switch.cpp
  )
  target_compile_features(test_config_switch PRIVATE cxx_std_17)
  target_compile_definitions(test_config_switch PRIVATE
    ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )
  target_link_libraries(test_config_switch
    slam_plugin_loader
    zkyd_mola::slam_engine
    test_plugins::test_plugins
  )
  ament_target_dependencies(test_config_switch pluginlib)

  ament_add_gtest(test_bad_manifests
    ${CMAKE_CURRENT_SOURCE_DIR}/../../system_tests/plugin_loader/test_bad_manifests.cpp
  )
  target_compile_features(test_bad_manifests PRIVATE cxx_std_17)
  target_compile_definitions(test_bad_manifests PRIVATE
    ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../.."
  )
  target_link_libraries(test_bad_manifests
    slam_plugin_loader
    test_plugins::test_plugins
  )
  ament_target_dependencies(test_bad_manifests pluginlib)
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
ament_export_dependencies(pluginlib slam_core_api slam_engine slam_ros_api yaml-cpp)
ament_package()
