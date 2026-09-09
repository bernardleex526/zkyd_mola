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


namespace {
TEST(FastLio2Extrinsics, BodyPoseCovarianceAndTwistReferToRobotBase) {
  AdapterConfig config;
  config.T_base_body.t = Eigen::Vector3d(1, 0, 0);
  config.T_base_body.q = Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ());
  FastLio2Pipeline pipeline;
  ASSERT_TRUE(pipeline.configure(config).isOk());
  auto input = odometry(1'000'000'000, 10.0, 1.5707963267948966);
  input.twist.twist.linear.x = 1.0;
  input.twist.twist.angular.z = 0.1;
  for (std::size_t i=0; i<6; ++i) input.twist.covariance[i*6+i] = 1.0;
  const auto update = pipeline.addOdometry(input);
  ASSERT_TRUE(update.ok()); ASSERT_TRUE(update.value->canonical_odometry.has_value());
  const auto& output = *update.value->canonical_odometry;
  EXPECT_NEAR(output.pose.pose.position.x, 9.0, 1e-10);
  EXPECT_NEAR(output.pose.pose.position.y, 0.0, 1e-10);
  EXPECT_NEAR(output.pose.pose.orientation.w, 1.0, 1e-10);
  EXPECT_NEAR(output.pose.pose.orientation.z, 0.0, 1e-10);
  EXPECT_NEAR(output.pose.covariance[7], 8.0, 1e-10);
  EXPECT_NEAR(output.pose.covariance[11], -6.0, 1e-10);
  EXPECT_NEAR(output.pose.covariance[14], 8.0, 1e-10);
  EXPECT_NEAR(output.twist.twist.linear.x, 0.0, 1e-10);
  EXPECT_NEAR(output.twist.twist.linear.y, 0.9, 1e-10);
  EXPECT_NEAR(output.twist.twist.angular.z, 0.1, 1e-10);
  EXPECT_NEAR(output.twist.covariance[7], 2.0, 1e-10);
  const auto paired = pipeline.addCloud(cloud(1'000'000'000));
  ASSERT_TRUE(paired.ok()); ASSERT_EQ(paired.value->keyframes.size(), 1u);
  EXPECT_NEAR(paired.value->keyframes[0].T_odom_base.t.x(), 9.0, 1e-10);
  EXPECT_NEAR(paired.value->keyframes[0].odom_covariance(4,4), 8.0, 1e-10);
}

TEST(FastLio2Extrinsics, RejectsInvalidBodyCalibration) {
  AdapterConfig config;
  config.T_base_body.q.w() = 2.0;
  FastLio2Pipeline pipeline;
  EXPECT_FALSE(pipeline.configure(config).isOk());
}
}
