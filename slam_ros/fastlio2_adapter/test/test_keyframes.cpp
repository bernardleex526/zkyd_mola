#include <gtest/gtest.h>

#include "test_support.hpp"
#include "zkyd_mola/fastlio2_adapter/fastlio2_adapter.hpp"

namespace {

using namespace zkyd;
using namespace zkyd::fastlio2_adapter;
using namespace zkyd::fastlio2_adapter::test;

std::vector<LocalMapFrame> feed(FastLio2Pipeline& pipeline,
                                std::int64_t stamp_ns, double x,
                                double yaw = 0.0) {
  EXPECT_TRUE(pipeline.addOdometry(odometry(stamp_ns, x, yaw)).ok());
  auto result = pipeline.addCloud(cloud(stamp_ns));
  EXPECT_TRUE(result.ok()) << result.status.message;
  return result.ok() ? std::move(result.value->keyframes)
                     : std::vector<LocalMapFrame>{};
}

TEST(FastLio2Keyframes, UsesDistanceRotationOrTimeThresholds) {
  AdapterConfig config;
  config.keyframe_distance_m = 1.0;
  config.keyframe_rotation_rad = 0.25;
  config.keyframe_max_interval_ns = 1'000'000'000;
  FastLio2Pipeline pipeline;
  ASSERT_TRUE(pipeline.configure(config).isOk());
  pipeline.reset();

  auto first = feed(pipeline, 1'000'000'000, 0.0);
  auto below = feed(pipeline, 1'100'000'000, 0.2, 0.1);
  auto distance = feed(pipeline, 1'200'000'000, 1.0, 0.0);
  auto rotation = feed(pipeline, 1'300'000'000, 1.0, 0.25);
  auto interval = feed(pipeline, 2'300'000'000, 1.0, 0.25);

  ASSERT_EQ(first.size(), 1U);
  EXPECT_TRUE(below.empty());
  ASSERT_EQ(distance.size(), 1U);
  ASSERT_EQ(rotation.size(), 1U);
  ASSERT_EQ(interval.size(), 1U);
  EXPECT_EQ(first.front().keyframe_id, 0U);
  EXPECT_EQ(distance.front().keyframe_id, 1U);
  EXPECT_EQ(rotation.front().keyframe_id, 2U);
  EXPECT_EQ(interval.front().keyframe_id, 3U);
}

TEST(FastLio2Keyframes, ResetRestartsIdsAndDecisionState) {
  FastLio2Pipeline pipeline;
  ASSERT_TRUE(pipeline.configure(AdapterConfig{}).isOk());
  pipeline.reset();
  ASSERT_EQ(feed(pipeline, 1'000'000'000, 0.0).front().keyframe_id, 0U);
  pipeline.reset();
  const auto restarted = feed(pipeline, 2'000'000'000, 100.0);
  ASSERT_EQ(restarted.size(), 1U);
  EXPECT_EQ(restarted.front().keyframe_id, 0U);
}

}  // namespace
