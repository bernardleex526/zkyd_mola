#include <gtest/gtest.h>

#include "test_support.hpp"
#include "zkyd_mola/fastlio2_adapter/fastlio2_adapter.hpp"

namespace {

using namespace zkyd;
using namespace zkyd::fastlio2_adapter;
using namespace zkyd::fastlio2_adapter::test;

TEST(FastLio2Sync, MatchesNearestMessagesAndOrdersCrossTopicArrival) {
  AdapterConfig config;
  config.sync_window_ns = 50'000'000;
  config.message_timeout_ns = 200'000'000;
  config.keyframe_max_interval_ns = 1;
  FastLio2Pipeline pipeline;
  ASSERT_TRUE(pipeline.configure(config).isOk());
  pipeline.reset();

  EXPECT_TRUE(pipeline.addOdometry(odometry(2'000'000'000)).ok());
  EXPECT_TRUE(pipeline.addOdometry(odometry(1'900'000'000)).ok());
  const auto first = pipeline.addCloud(cloud(1'920'000'000));
  const auto second = pipeline.addCloud(cloud(2'020'000'000));

  ASSERT_TRUE(first.ok()) << first.status.message;
  ASSERT_TRUE(second.ok()) << second.status.message;
  ASSERT_EQ(first.value->keyframes.size(), 1U);
  ASSERT_EQ(second.value->keyframes.size(), 1U);
  EXPECT_EQ(first.value->keyframes.front().keyframe_id, 0U);
  EXPECT_EQ(first.value->keyframes.front().timestamp_ns, 1'900'000'000);
  EXPECT_EQ(second.value->keyframes.front().keyframe_id, 1U);
  EXPECT_EQ(second.value->keyframes.front().timestamp_ns, 2'000'000'000);
}

TEST(FastLio2Sync, RejectsDuplicateStampsAndExpiresUnmatchedData) {
  AdapterConfig config;
  config.sync_window_ns = 50'000'000;
  config.message_timeout_ns = 100'000'000;
  FastLio2Pipeline pipeline;
  ASSERT_TRUE(pipeline.configure(config).isOk());
  pipeline.reset();

  ASSERT_TRUE(pipeline.addOdometry(odometry(1'000'000'000)).ok());
  const auto duplicate = pipeline.addOdometry(odometry(1'000'000'000));
  EXPECT_FALSE(duplicate.ok());

  ASSERT_TRUE(pipeline.addCloud(cloud(2'000'000'000)).ok());
  ASSERT_TRUE(pipeline.addOdometry(odometry(2'500'000'000)).ok());

  const AdapterMetrics metrics = pipeline.metrics();
  EXPECT_EQ(metrics.duplicate_odometry, 1U);
  EXPECT_GE(metrics.unmatched_cloud_dropped, 1U);
  EXPECT_GE(metrics.unmatched_odometry_dropped, 1U);
}

TEST(FastLio2Sync, EmitsCanonicalOdometryOnlyForMonotonicValidInput) {
  AdapterConfig config;
  config.odom_frame = "odom";
  config.base_frame = "base_link";
  FastLio2Pipeline pipeline;
  ASSERT_TRUE(pipeline.configure(config).isOk());
  pipeline.reset();

  const auto newest = pipeline.addOdometry(odometry(2'000'000'000, 3.0));
  const auto older = pipeline.addOdometry(odometry(1'000'000'000, 1.0));

  ASSERT_TRUE(newest.ok());
  ASSERT_TRUE(newest.value->canonical_odometry.has_value());
  EXPECT_EQ(newest.value->canonical_odometry->header.frame_id, "odom");
  EXPECT_EQ(newest.value->canonical_odometry->child_frame_id, "base_link");
  EXPECT_DOUBLE_EQ(newest.value->canonical_odometry->pose.pose.position.x, 3.0);
  ASSERT_TRUE(older.ok());
  EXPECT_FALSE(older.value->canonical_odometry.has_value());
  EXPECT_EQ(pipeline.metrics().late_tf_suppressed, 1U);
}

}  // namespace
