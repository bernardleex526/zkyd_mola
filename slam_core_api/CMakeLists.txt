cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(zkyd_mola_slam_core_api LANGUAGES CXX)
endif()

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(slam_core_api STATIC
  src/types.cpp
  src/validation.cpp
)
add_library(zkyd_mola::slam_core_api ALIAS slam_core_api)

target_compile_features(slam_core_api PUBLIC cxx_std_17)
target_include_directories(slam_core_api PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_core_api PUBLIC Eigen3::Eigen)
