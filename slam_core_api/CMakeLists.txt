cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(slam_core_api VERSION 0.1.0 LANGUAGES CXX)
endif()

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

include(CMakePackageConfigHelpers)
include(GNUInstallDirs)

add_library(slam_core_api STATIC
  src/types.cpp
  src/validation.cpp
  src/uncertainty.cpp
)
add_library(zkyd_mola::slam_core_api ALIAS slam_core_api)
set_target_properties(slam_core_api PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_compile_features(slam_core_api PUBLIC cxx_std_17)
target_include_directories(slam_core_api PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_core_api PUBLIC Eigen3::Eigen)

install(TARGETS slam_core_api
  EXPORT slam_core_apiTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/slam_core_api)

set(slam_core_api_cmake_dir ${CMAKE_INSTALL_LIBDIR}/cmake/slam_core_api)
configure_package_config_file(
  cmake/slam_core_apiConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/slam_core_apiConfig.cmake
  INSTALL_DESTINATION ${slam_core_api_cmake_dir}
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/slam_core_apiConfigVersion.cmake
  VERSION 0.1.0
  COMPATIBILITY SameMajorVersion
)
install(EXPORT slam_core_apiTargets
  FILE slam_core_apiTargets.cmake
  NAMESPACE zkyd_mola::
  DESTINATION ${slam_core_api_cmake_dir}
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/slam_core_apiConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/slam_core_apiConfigVersion.cmake
  DESTINATION ${slam_core_api_cmake_dir}
)
