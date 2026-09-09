include(FetchContent)
FetchContent_Declare(googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

set(ZKYD_CORE_TEST_SOURCES
  test_core_types.cpp
  test_validation.cpp
  test_uncertainty.cpp
  test_engine_lifecycle.cpp
  test_engine_config.cpp
  test_reorder_buffer.cpp
  test_engine_ordering.cpp
  test_occupancy_projection.cpp
  test_global_map_rebuild.cpp
  test_submap_builder.cpp
  test_loop_pipeline.cpp
  test_failure_isolation.cpp
)
if(ZKYD_ENABLE_GTSAM)
  list(APPEND ZKYD_CORE_TEST_SOURCES
    test_gtsam_backend_contract.cpp
    test_gtsam_loop_closure.cpp
  )
endif()

add_executable(slam_modular_core_tests ${ZKYD_CORE_TEST_SOURCES})
target_link_libraries(slam_modular_core_tests PRIVATE
  slam_core_api
  slam_engine
  map_voxel
  projection_occupancy
  detector_scancontext
  GTest::gtest_main
)
if(ZKYD_ENABLE_GTSAM)
  target_link_libraries(slam_modular_core_tests PRIVATE backend_gtsam)
  target_compile_definitions(slam_modular_core_tests PRIVATE
    ZKYD_ENABLE_GTSAM_TESTS)
endif()
target_compile_definitions(slam_modular_core_tests PRIVATE
  ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../")

include(GoogleTest)
gtest_discover_tests(slam_modular_core_tests)
