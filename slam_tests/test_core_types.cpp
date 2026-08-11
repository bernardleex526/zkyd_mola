#include <gtest/gtest.h>

#include "zkyd_mola/core/parameters.hpp"
#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/core/types.hpp"
#include "test_fakes.hpp"

#include <cstdint>
#include <type_traits>

using namespace zkyd;

TEST(CoreTypes, UsesFixedWidthIdentifiersAndNanosecondTime) {
  static_assert(std::is_same_v<KeyframeId, std::uint64_t>);
  static_assert(std::is_same_v<RevisionId, std::uint64_t>);
  static_assert(std::is_same_v<TimestampNs, std::int64_t>);

  EXPECT_EQ(sizeof(KeyframeId), 8u);
  EXPECT_EQ(sizeof(TimestampNs), 8u);
}

TEST(CoreTypes, PoseCompositionAndRelativeTransformRoundTrip) {
  Pose3D origin;
  origin.t = Eigen::Vector3d(1.0, 2.0, 3.0);
  origin.q = Eigen::Quaterniond(
      Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));

  Pose3D delta;
  delta.t = Eigen::Vector3d(2.0, 0.0, 0.0);
  delta.q = Eigen::Quaterniond(
      Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ()));

  const Pose3D composed = origin.composedWith(delta);
  const Pose3D recovered = composed.relativeTo(origin);

  EXPECT_TRUE(recovered.t.isApprox(delta.t, 1e-12));
  EXPECT_TRUE(recovered.q.toRotationMatrix().isApprox(
      delta.q.toRotationMatrix(), 1e-12));
}

TEST(CoreTypes, VoxelDownsampleProducesDeterministicCentroids) {
  PointCloud cloud;
  cloud.points = {
      {0.0F, 0.0F, 0.0F, 2.0F},
      {0.2F, 0.0F, 0.0F, 4.0F},
      {2.0F, 0.0F, 0.0F, 8.0F},
  };

  const PointCloud filtered = cloud.downsampleVoxel(1.0);

  ASSERT_EQ(filtered.points.size(), 2u);
  EXPECT_FLOAT_EQ(filtered.points[0].x, 0.1F);
  EXPECT_FLOAT_EQ(filtered.points[0].intensity, 3.0F);
  EXPECT_FLOAT_EQ(filtered.points[1].x, 2.0F);
  EXPECT_FLOAT_EQ(filtered.points[1].intensity, 8.0F);
}

TEST(CoreStatus, ResultIsSuccessfulOnlyWithOkStatusAndValue) {
  const Result<int> success = Result<int>::success(7);
  const Result<int> failure = Result<int>::failure(Status::error(
      ErrorCode::InvalidData, "validator", "validate", "bad value"));
  const Result<int> malformed{Status::okStatus(), std::nullopt};

  ASSERT_TRUE(success.ok());
  ASSERT_TRUE(success.value.has_value());
  EXPECT_EQ(*success.value, 7);
  EXPECT_FALSE(failure.ok());
  EXPECT_FALSE(failure.value.has_value());
  EXPECT_FALSE(malformed.ok());
}

TEST(CoreParameters, StoresOnlyContractedValueKinds) {
  ParameterMap parameters;
  parameters.emplace("enabled", true);
  parameters.emplace("count", std::int64_t{4});
  parameters.emplace("threshold", 0.25);
  parameters.emplace("name", std::string("backend"));
  parameters.emplace("levels", std::vector<std::int64_t>{1, 2});

  EXPECT_EQ(std::get<bool>(parameters.at("enabled")), true);
  EXPECT_EQ(std::get<std::int64_t>(parameters.at("count")), 4);
  EXPECT_DOUBLE_EQ(std::get<double>(parameters.at("threshold")), 0.25);
  EXPECT_EQ(std::get<std::string>(parameters.at("name")), "backend");
}
