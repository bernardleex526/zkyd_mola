cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(zkyd_mola_detector_scancontext LANGUAGES CXX)
endif()

if(NOT TARGET slam_core_api)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../slam_core_api
                   ${CMAKE_CURRENT_BINARY_DIR}/slam_core_api)
endif()

add_library(detector_scancontext STATIC
  src/scan_context_detector.cpp
)
add_library(zkyd_mola::detector_scancontext ALIAS detector_scancontext)

target_compile_features(detector_scancontext PUBLIC cxx_std_17)
target_include_directories(detector_scancontext PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(detector_scancontext PUBLIC slam_core_api)
