find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(GTSAM REQUIRED)

add_library(slam_core STATIC
  src/version.cpp
  src/datatypes.cpp
  src/gtsam_backend.cpp
  src/scan_context.cpp
  src/reloc_scancontext.cpp
  src/engine.cpp
  src/dummy_odom.cpp
  src/dummy_map.cpp
)
target_include_directories(slam_core PUBLIC include)
target_link_libraries(slam_core PUBLIC Eigen3::Eigen yaml-cpp gtsam)
