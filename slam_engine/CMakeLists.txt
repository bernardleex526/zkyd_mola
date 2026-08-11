cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(zkyd_mola_slam_engine LANGUAGES CXX)
endif()

if(NOT TARGET slam_core_api)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../slam_core_api
                   ${CMAKE_CURRENT_BINARY_DIR}/slam_core_api)
endif()

add_library(slam_engine INTERFACE)
add_library(zkyd_mola::slam_engine ALIAS slam_engine)

target_compile_features(slam_engine INTERFACE cxx_std_17)
target_include_directories(slam_engine INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_engine INTERFACE slam_core_api)
