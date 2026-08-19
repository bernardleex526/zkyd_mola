#include <gtest/gtest.h>
#include <rmw/types.h>

#include <limits>
#include <string>

#include "test_support.hpp"
#include "zkyd_mola/fastlio2_adapter/fastlio2_adapter.hpp"

namespace {

using namespace zkyd;
using namespace zkyd::fastlio2_adapter;
using namespace zkyd::fastlio2_adapter::test;

TEST(FastLio2Covariance, ConvertsRosTranslationFirstToGtsamRotationFirst) {
  std::array<double, 36> ros_covariance{};
  for (std::size_t index = 0; index < 6; ++index) {
    ros_covariance[index * 6 + index] = static_cast<double>(index + 1);
  }

  const auto converted = convertRosCovariance(ros_covariance);

  ASSERT_TRUE(converted.ok()) << converted.status.message;
  EXPECT_DOUBLE_EQ((*converted.value)(0, 0), 4.0);
  EXPECT_DOUBLE_EQ((*converted.value)(1, 1), 5.0);
  EXPECT_DOUBLE_EQ((*converted.value)(2, 2), 6.0);
  EXPECT_DOUBLE_EQ((*converted.value)(3, 3), 1.0);
  EXPECT_DOUBLE_EQ((*converted.value)(4, 4), 2.0);
  EXPECT_DOUBLE_EQ((*converted.value)(5, 5), 3.0);
}

TEST(FastLio2Validation, RejectsBadFramesQuaternionCovarianceAndPoints) {
  FastLio2Pipeline pipeline;
  ASSERT_TRUE(pipeline.configure(AdapterConfig{}).isOk());
  pipeline.reset();

  EXPECT_FALSE(
      pipeline.addOdometry(odometry(1, 0.0, 0.0, "wrong", "body")).ok());

  auto bad_quaternion = odometry(2);
  bad_quaternion.pose.pose.orientation.w = 2.0;
  EXPECT_FALSE(pipeline.addOdometry(bad_quaternion).ok());

  auto bad_covariance = odometry(3);
  bad_covariance.pose.covariance[0] = -1.0;
  EXPECT_FALSE(pipeline.addOdometry(bad_covariance).ok());

  auto bad_cloud = cloud(4, std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(pipeline.addCloud(bad_cloud).ok());
  EXPECT_EQ(pipeline.metrics().invalid_messages, 4U);
}

TEST(FastLio2Qos, MatchesReliableOdometryAndBestEffortSensorCloud) {
  const auto odometry_profile =
      FastLio2Adapter::odometryQos().get_rmw_qos_profile();
  const auto cloud_profile = FastLio2Adapter::cloudQos().get_rmw_qos_profile();

  EXPECT_EQ(odometry_profile.reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(odometry_profile.depth, 20U);
  EXPECT_EQ(cloud_profile.reliability, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  EXPECT_EQ(cloud_profile.depth, 20U);
}

// The legacy in-process adapter does not implement the localization pose
// channel, so calling setLocalizationCallback on it must fall through to the
// LmrSourcePlugin default and report the channel as unsupported (non-ok).
TEST(FastLio2Defaults, LocalizationCallbackIsUnsupportedUntilOverridden) {
  FastLio2Adapter adapter;
  const Status status =
      adapter.setLocalizationCallback([](const auto&) { (void)0; });
  EXPECT_FALSE(status.isOk());
  EXPECT_EQ(status.code, ErrorCode::InvalidState);
  EXPECT_EQ(status.operation, "setLocalizationCallback");
  EXPECT_NE(status.message.find("not supported"), std::string::npos);
}

}  // namespace
