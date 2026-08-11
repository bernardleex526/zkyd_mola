cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(zkyd_mola_map_voxel LANGUAGES CXX)
endif()

if(NOT TARGET slam_core_api)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../slam_core_api
                   ${CMAKE_CURRENT_BINARY_DIR}/slam_core_api)
endif()

add_library(map_voxel STATIC
  src/voxel_global_map.cpp
)
add_library(zkyd_mola::map_voxel ALIAS map_voxel)

target_compile_features(map_voxel PUBLIC cxx_std_17)
target_include_directories(map_voxel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(map_voxel PUBLIC slam_core_api)
