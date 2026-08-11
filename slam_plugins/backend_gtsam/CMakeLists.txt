cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(zkyd_mola_backend_gtsam LANGUAGES CXX)
endif()

if(NOT TARGET slam_core_api)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../slam_core_api
                   ${CMAKE_CURRENT_BINARY_DIR}/slam_core_api)
endif()

find_package(GTSAM REQUIRED)

add_library(backend_gtsam STATIC
  src/gtsam_backend.cpp
)
add_library(zkyd_mola::backend_gtsam ALIAS backend_gtsam)

target_compile_features(backend_gtsam PUBLIC cxx_std_17)
target_include_directories(backend_gtsam PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(backend_gtsam PUBLIC slam_core_api gtsam)
