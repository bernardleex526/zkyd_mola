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
