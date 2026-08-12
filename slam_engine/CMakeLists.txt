cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(slam_engine VERSION 0.1.0 LANGUAGES CXX)
endif()

if(NOT TARGET slam_core_api AND NOT TARGET zkyd_mola::slam_core_api)
  find_package(slam_core_api CONFIG QUIET)
  if(NOT TARGET zkyd_mola::slam_core_api)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../slam_core_api
                     ${CMAKE_CURRENT_BINARY_DIR}/slam_core_api)
  endif()
endif()

find_package(yaml-cpp REQUIRED)

include(CMakePackageConfigHelpers)
include(GNUInstallDirs)

add_library(slam_engine STATIC
  src/engine.cpp
  src/engine_config.cpp
  src/reorder_buffer.cpp
  src/submap_builder.cpp
)
add_library(zkyd_mola::slam_engine ALIAS slam_engine)
set_target_properties(slam_engine PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_compile_features(slam_engine PUBLIC cxx_std_17)
target_include_directories(slam_engine PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_engine PUBLIC zkyd_mola::slam_core_api yaml-cpp)

install(TARGETS slam_engine
  EXPORT slam_engineTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/slam_engine)

set(slam_engine_cmake_dir ${CMAKE_INSTALL_LIBDIR}/cmake/slam_engine)
configure_package_config_file(
  cmake/slam_engineConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/slam_engineConfig.cmake
  INSTALL_DESTINATION ${slam_engine_cmake_dir}
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/slam_engineConfigVersion.cmake
  VERSION 0.1.0
  COMPATIBILITY SameMajorVersion
)
install(EXPORT slam_engineTargets
  FILE slam_engineTargets.cmake
  NAMESPACE zkyd_mola::
  DESTINATION ${slam_engine_cmake_dir}
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/slam_engineConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/slam_engineConfigVersion.cmake
  DESTINATION ${slam_engine_cmake_dir}
)
