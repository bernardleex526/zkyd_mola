#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cmath>
#include <vector>

#include "zkyd_mola/engine/submap_builder.hpp"

using namespace zkyd;

namespace {

LocalMapFrame frame(KeyframeId id, double x, double y = 0.0) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = static_cast<TimestampNs>(id * 1'000'000);
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.cloud_frame = "base_link";
  result.T_odom_base.t = Eigen::Vector3d{x, y, 0.0};
  result.local_cloud.points.push_back(
      {0.0F, 0.0F, 0.0F, static_cast<float>(id)});
  return result;
}

}  // namespace

TEST(SubmapBuilder, BuildsAnchorCenteredWindowAndCandidateToCurrentGuess) {
  std::vector<LocalMapFrame> trajectory;
  for (KeyframeId id = 0; id <= 12; ++id) {
    trajectory.push_back(frame(id, static_cast<double>(id)));
  }

  LoopCandidate candidate;
  candidate.keyframe_id = 6;
  candidate.initial_guess.t = Eigen::Vector3d{99.0, 99.0, 99.0};
  const double scan_context_yaw = 0.35;
  candidate.initial_guess.q = Eigen::Quaterniond(
      Eigen::AngleAxisd(scan_context_yaw, Eigen::Vector3d::UnitZ()));
  const LocalMapFrame current = frame(20, 20.0, 2.0);

  const auto built = SubmapBuilder{5}.build(candidate, current, trajectory);

  ASSERT_TRUE(built.ok()) << built.status.message;
  ASSERT_EQ(built.value->submap.member_keyframes.size(), 11u);
  ASSERT_EQ(built.value->submap.points_in_anchor_frame.points.size(), 11u);
  for (std::size_t index = 0; index < 11; ++index) {
    EXPECT_EQ(built.value->submap.member_keyframes[index], index + 1);
    EXPECT_NEAR(built.value->submap.points_in_anchor_frame.points[index].x,
                static_cast<double>(index) - 5.0, 1e-6);
  }
  EXPECT_NEAR(built.value->initial_guess.t.x(), 14.0, 1e-9);
  EXPECT_NEAR(built.value->initial_guess.t.y(), 2.0, 1e-9);
  EXPECT_NEAR(built.value->initial_guess.t.z(), 0.0, 1e-9);
  const Eigen::Quaterniond expected_yaw(
      Eigen::AngleAxisd(scan_context_yaw, Eigen::Vector3d::UnitZ()));
  EXPECT_LT(built.value->initial_guess.q.angularDistance(expected_yaw), 1e-9);
}

TEST(SubmapBuilder, RejectsASelectedMemberWithoutACloud) {
  std::vector<LocalMapFrame> trajectory;
  for (KeyframeId id = 0; id <= 12; ++id) {
    trajectory.push_back(frame(id, static_cast<double>(id)));
  }
  trajectory[4].local_cloud.points.clear();
  LoopCandidate candidate;
  candidate.keyframe_id = 6;

  const auto built =
      SubmapBuilder{5}.build(candidate, frame(20, 20.0), trajectory);

  EXPECT_FALSE(built.ok());
  EXPECT_EQ(built.status.code, ErrorCode::InvalidData);
}

TEST(SubmapBuilder, DescriptorYawPreservesOdometryRollAndPitch) {
  auto anchor = frame(0, 0.0);
  auto current = frame(20, 0.2);
  const double yaw = 0.6, pitch = -0.8, roll = 1.0;
  current.T_odom_base.q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
  LoopCandidate candidate;
  candidate.keyframe_id = 0;
  candidate.initial_guess.q = Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ());
  const auto result = SubmapBuilder{0}.build(candidate, current, {anchor});
  ASSERT_TRUE(result.ok());
  const Eigen::Quaterniond expected =
      Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
  EXPECT_LT(result.value->initial_guess.q.angularDistance(expected), 1e-9);
  EXPECT_LT((result.value->initial_guess.t - current.T_odom_base.t).norm(), 1e-9);
}
