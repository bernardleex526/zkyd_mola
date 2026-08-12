cmake_minimum_required(VERSION 3.16)
project(zkyd_mola LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

add_subdirectory(slam_core_api)
add_subdirectory(slam_engine)
add_subdirectory(slam_plugins/backend_gtsam)
add_subdirectory(slam_plugins/map_voxel)
add_subdirectory(slam_plugins/detector_scancontext)
add_subdirectory(slam_plugins/registration_open3d)
add_subdirectory(slam_plugins/projection_occupancy)
add_subdirectory(slam_tests)
