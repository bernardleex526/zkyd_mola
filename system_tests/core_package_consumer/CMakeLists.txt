cmake_minimum_required(VERSION 3.16)
project(core_package_consumer LANGUAGES CXX)

find_package(slam_core_api CONFIG REQUIRED)
find_package(slam_engine CONFIG REQUIRED)

add_executable(core_package_consumer main.cpp)
target_compile_features(core_package_consumer PRIVATE cxx_std_17)
target_link_libraries(core_package_consumer PRIVATE
  zkyd_mola::slam_core_api
  zkyd_mola::slam_engine
)
