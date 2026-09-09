#include <gtest/gtest.h>

#include "zkyd_mola/projection_occupancy/height_filtered_projection.hpp"

using namespace zkyd;

TEST(OccupancyProjection, UnobservedCellsRemainUnknownBetweenObstacleReturns) {
  HeightFilteredProjection projection;
  ASSERT_TRUE(projection.configure({{"resolution_m", 1.0}}).isOk());
  ASSERT_TRUE(projection.resetSession().isOk());
  ASSERT_TRUE(projection.start().isOk());
  MapRevision map;
  map.revision_id = 7;
  map.points.points = {{0.F, 0.F, .5F, 1.F}, {2.F, 2.F, .5F, 1.F}};
  const auto result = projection.project(map);
  ASSERT_TRUE(result.ok());
  const auto& grid = *result.value;
  ASSERT_EQ(grid.width, 3U);
  ASSERT_EQ(grid.height, 3U);
  EXPECT_EQ(grid.revision_id, 7U);
  EXPECT_EQ(grid.cells.front(), 100);
  EXPECT_EQ(grid.cells.back(), 100);
  for (std::size_t i = 1; i + 1 < grid.cells.size(); ++i) {
    EXPECT_EQ(grid.cells[i], -1) << i;
  }
}

TEST(OccupancyProjection, HeightFilteredReturnDoesNotCreateFreeSpace) {
  HeightFilteredProjection projection;
  ASSERT_TRUE(projection.configure({{"resolution_m", 1.0}}).isOk());
  ASSERT_TRUE(projection.resetSession().isOk());
  ASSERT_TRUE(projection.start().isOk());
  MapRevision map;
  map.points.points = {{0.F, 0.F, .5F, 1.F}, {2.F, 2.F, .5F, 1.F},
                       {1.F, 1.F, 5.F, 1.F}};
  const auto result = projection.project(map);
  ASSERT_TRUE(result.ok());
  ASSERT_EQ(result.value->cells.size(), 9U);
  EXPECT_EQ(result.value->cells[4], -1);
}


TEST(OccupancyProjection, RaysClearObservedCellsButStopAtObstacles) {
  HeightFilteredProjection projection;
  ASSERT_TRUE(projection.configure({{"resolution_m", 1.0}}).isOk());
  ASSERT_TRUE(projection.resetSession().isOk());
  ASSERT_TRUE(projection.start().isOk());
  MapRevision map;
  auto scans = std::make_shared<std::vector<ScanObservation>>();
  ScanObservation scan;
  scan.origin = Eigen::Vector3d(0., 0., .5);
  scan.returns.points = {{4.F, 0.F, .5F, 1.F}, {4.F, 2.F, .5F, 1.F}};
  scans->push_back(scan);
  map.observations = scans;
  map.points.points = {{2.F, 0.F, .5F, 1.F}};
  auto result = projection.project(map);
  ASSERT_TRUE(result.ok());
  ASSERT_EQ(result.value->width, 5U);
  ASSERT_EQ(result.value->height, 3U);
  EXPECT_EQ(result.value->cells[0], 0);
  EXPECT_EQ(result.value->cells[1], 0);
  EXPECT_EQ(result.value->cells[2], 100);
  EXPECT_EQ(result.value->cells[3], -1);
  EXPECT_EQ(result.value->cells[4], 100);
  EXPECT_EQ(result.value->cells[10], -1);
  EXPECT_EQ(result.value->cells[14], 100);
}

TEST(OccupancyProjection, OutsideHeightBandCannotClearTheSlice) {
  HeightFilteredProjection projection;
  ASSERT_TRUE(projection.configure({{"resolution_m", 1.0}}).isOk());
  ASSERT_TRUE(projection.resetSession().isOk());
  ASSERT_TRUE(projection.start().isOk());
  MapRevision map;
  auto scans = std::make_shared<std::vector<ScanObservation>>();
  ScanObservation scan;
  scan.origin = Eigen::Vector3d(0., 0., 5.);
  scan.returns.points = {{0.F, 0.F, .5F, 1.F}, {2.F, 0.F, .5F, 1.F}};
  scans->push_back(scan);
  map.observations = scans;
  auto result = projection.project(map);
  ASSERT_TRUE(result.ok());
  EXPECT_EQ(result.value->cells[1], -1);
}

TEST(OccupancyProjection, RejectsExcessiveGridBeforeAllocation) {
  HeightFilteredProjection projection;
  ASSERT_TRUE(projection.configure({{"resolution_m", 1.0}, {"max_grid_cells", std::int64_t{4}}}).isOk());
  ASSERT_TRUE(projection.resetSession().isOk());
  ASSERT_TRUE(projection.start().isOk());
  MapRevision map;
  map.points.points = {{0.F, 0.F, .5F, 1.F}, {10.F, 10.F, .5F, 1.F}};
  const auto result = projection.project(map);
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidData);
}


TEST(OccupancyProjection, FractionalRayOnlyClearsCellsItActuallyCrosses) {
  HeightFilteredProjection projection;
  ASSERT_TRUE(projection.configure({{"resolution_m", 1.0}}).isOk());
  ASSERT_TRUE(projection.resetSession().isOk());
  ASSERT_TRUE(projection.start().isOk());
  MapRevision map;
  auto scans = std::make_shared<std::vector<ScanObservation>>();
  ScanObservation scan;
  scan.origin = Eigen::Vector3d(.01, .01, .5);
  scan.returns.points = {{2.99F, 1.00001F, .5F, 1.F}};
  scans->push_back(scan);
  map.observations = scans;
  auto result = projection.project(map);
  ASSERT_TRUE(result.ok());
  ASSERT_EQ(result.value->width, 3U);
  ASSERT_EQ(result.value->height, 2U);
  EXPECT_EQ(result.value->cells[1], 0);
  EXPECT_EQ(result.value->cells[4], -1);
  map.points.points.push_back({1.5F, .2F, .5F, 1.F});
  result = projection.project(map);
  ASSERT_TRUE(result.ok());
  EXPECT_EQ(result.value->cells[1], 100);
  EXPECT_EQ(result.value->cells[2], -1);
}
