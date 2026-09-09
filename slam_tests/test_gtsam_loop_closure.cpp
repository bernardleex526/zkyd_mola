#include <gtest/gtest.h>

#include "zkyd_mola/backend_gtsam/gtsam_backend.hpp"

#include <Eigen/Geometry>

#include <cmath>

using namespace zkyd;

namespace {

constexpr int kSegmentCount = 40;
constexpr double kRadiusM = 10.0;

Eigen::Isometry3d truthPose(int index) {
  const double angle =
      2.0 * std::acos(-1.0) * static_cast<double>(index) /
      static_cast<double>(kSegmentCount);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() =
      Eigen::Vector3d(kRadiusM * std::cos(angle),
                      kRadiusM * std::sin(angle), 0.0);
  pose.linear() =
      Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

LocalMapFrame frame(KeyframeId id, const Eigen::Isometry3d& pose) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = static_cast<TimestampNs>(id * 1'000'000);
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.cloud_frame = "lidar";
  result.T_odom_base = Pose3D::fromIsometry(pose);
  return result;
}

RelativeConstraint edge(ConstraintType type, KeyframeId from,
                        KeyframeId to, const Eigen::Isometry3d& delta,
                        double information_scale = 1.0) {
  RelativeConstraint result;
  result.type = type;
  result.from = from;
  result.to = to;
  result.T_from_to = Pose3D::fromIsometry(delta);
  result.information *= information_scale;
  return result;
}

}  // namespace

TEST(GtsamLoopClosure, CorrectsSyntheticCircleClosureError) {
  GtsamBackend backend;
  ASSERT_TRUE(backend.configure({}).isOk());
  ASSERT_TRUE(backend.resetSession().isOk());
  ASSERT_TRUE(backend.start().isOk());

  Eigen::Isometry3d drifted = Eigen::Isometry3d::Identity();
  ASSERT_TRUE(backend.addKeyframe(frame(0, drifted)).isOk());
  const double yaw_bias = 0.008727;
  for (int index = 0; index < kSegmentCount; ++index) {
    const Eigen::Isometry3d truth_delta =
        truthPose(index).inverse() * truthPose(index + 1);
    Eigen::Isometry3d noisy_delta = truth_delta;
    noisy_delta.linear() =
        Eigen::AngleAxisd(yaw_bias, Eigen::Vector3d::UnitZ())
            .toRotationMatrix() *
        truth_delta.linear();
    drifted = drifted * noisy_delta;

    ASSERT_TRUE(backend.addKeyframe(
                    frame(static_cast<KeyframeId>(index + 1), drifted))
                    .isOk());
    ASSERT_TRUE(backend.addConstraint(
                    edge(ConstraintType::Odometry,
                         static_cast<KeyframeId>(index),
                         static_cast<KeyframeId>(index + 1), noisy_delta))
                    .isOk());
  }
  EXPECT_GT(drifted.translation().norm(), 1.0);

  ASSERT_TRUE(backend.addConstraint(
                  edge(ConstraintType::Loop, 0, kSegmentCount,
                       Eigen::Isometry3d::Identity(), 100.0))
                  .isOk());
  const auto optimized = backend.optimize();

  ASSERT_TRUE(optimized.ok());
  ASSERT_EQ(optimized.value->T_map_base_by_keyframe.size(),
            static_cast<std::size_t>(kSegmentCount + 1));
  const Eigen::Vector3d closure_error =
      optimized.value->T_map_base_by_keyframe.at(kSegmentCount).t -
      optimized.value->T_map_base_by_keyframe.at(0).t;
  EXPECT_LT(closure_error.norm(), 0.1);
}

TEST(GtsamLoopClosure, GrossFalseLoopDoesNotDeformConsistentOdometry) {
  GtsamBackend backend;
  ASSERT_TRUE(backend.configure({}).isOk());
  ASSERT_TRUE(backend.resetSession().isOk());
  ASSERT_TRUE(backend.start().isOk());
  for (int i = 0; i <= 10; ++i) {
    auto pose = Eigen::Isometry3d::Identity();
    pose.translation().x() = 0.1 * i;
    ASSERT_TRUE(backend.addKeyframe(frame(i, pose)).isOk());
    if (i > 0) {
      auto delta = Eigen::Isometry3d::Identity();
      delta.translation().x() = 0.1;
      ASSERT_TRUE(backend.addConstraint(edge(ConstraintType::Odometry,
          i - 1, i, delta, 10000.)).isOk());
    }
  }
  auto false_delta = Eigen::Isometry3d::Identity();
  false_delta.translation().x() = 3.;
  ASSERT_TRUE(backend.addConstraint(edge(ConstraintType::Loop,
      0, 10, false_delta, 10000.)).isOk());
  const auto result = backend.optimize();
  ASSERT_TRUE(result.ok());
  EXPECT_NEAR(result.value->T_map_base_by_keyframe.at(10).t.x(), 1.0, 0.01);
}

TEST(GtsamLoopClosure, RejectsInvalidRobustScale) {
  GtsamBackend backend;
  EXPECT_FALSE(backend.configure({{"loop_robust_scale", 0.0}}).isOk());
  EXPECT_FALSE(backend.configure({{"loop_robust_scale", -1.0}}).isOk());
  EXPECT_FALSE(backend.configure({{"loop_robust_scale", std::string("1")}}).isOk());
  EXPECT_TRUE(backend.configure({{"loop_robust_scale", 2.0}}).isOk());
}
