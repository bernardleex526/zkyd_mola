include(FetchContent)
FetchContent_Declare(googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(slam_core_tests
  test_smoke.cpp
  test_datatypes.cpp
  test_modules.cpp
  test_gtsam_backend.cpp
  test_scan_context.cpp
  test_reloc_scancontext.cpp
  test_engine.cpp
  test_e2e.cpp
)
target_link_libraries(slam_core_tests PRIVATE slam_core GTest::gtest_main)
target_compile_definitions(slam_core_tests PRIVATE
  ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../")

add_executable(slam_modular_core_tests
  test_core_types.cpp
  test_validation.cpp
  test_engine_lifecycle.cpp
  test_engine_config.cpp
  test_reorder_buffer.cpp
  test_engine_ordering.cpp
  test_gtsam_backend_contract.cpp
  test_gtsam_loop_closure.cpp
  test_global_map_rebuild.cpp
  test_loop_pipeline.cpp
  test_failure_isolation.cpp
)
target_link_libraries(slam_modular_core_tests PRIVATE
  slam_core_api
  slam_engine
  backend_gtsam
  map_voxel
  detector_scancontext
  GTest::gtest_main
)
target_compile_definitions(slam_modular_core_tests PRIVATE
  ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../")

include(GoogleTest)
gtest_discover_tests(slam_core_tests)
gtest_discover_tests(slam_modular_core_tests)
