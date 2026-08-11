#include <gtest/gtest.h>

#include "zkyd_mola/backend_gtsam/gtsam_backend.hpp"

#include <future>
#include <limits>

using namespace zkyd;

namespace {

LocalMapFrame frame(KeyframeId id, double x = 0.0) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = static_cast<TimestampNs>(id * 1'000'000);
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.cloud_frame = "lidar";
  result.T_odom_base.t.x() = x;
  return result;
}

RelativeConstraint constraint(ConstraintType type, KeyframeId from,
                              KeyframeId to, double delta_x = 1.0) {
  RelativeConstraint result;
  result.type = type;
  result.from = from;
  result.to = to;
  result.T_from_to.t.x() = delta_x;
  return result;
}

void startBackend(GtsamBackend& backend) {
  ASSERT_TRUE(backend.configure({}).isOk());
  ASSERT_TRUE(backend.resetSession().isOk());
  ASSERT_TRUE(backend.start().isOk());
}

}  // namespace

TEST(GtsamBackendContract, AddKeyframeIsOnlyNodeCreationEntry) {
  GtsamBackend backend;
  startBackend(backend);

  const Status unknown =
      backend.addConstraint(constraint(ConstraintType::Odometry, 1, 2));

  EXPECT_EQ(unknown.code, ErrorCode::InvalidData);
  EXPECT_EQ(backend.keyCount(), 0u);
  ASSERT_TRUE(backend.addKeyframe(frame(1)).isOk());
  EXPECT_EQ(backend.keyCount(), 1u);
  EXPECT_EQ(backend.addKeyframe(frame(1)).code, ErrorCode::InvalidData);
  EXPECT_EQ(backend.keyCount(), 1u);
}

TEST(GtsamBackendContract, PriorReferencesOnlyToAndDoesNotCreatePhantomKey) {
  GtsamBackend backend;
  startBackend(backend);
  ASSERT_TRUE(backend.addKeyframe(frame(7, 2.0)).isOk());

  RelativeConstraint prior =
      constraint(ConstraintType::Prior, 999, 7, 2.0);
  ASSERT_TRUE(backend.addConstraint(prior).isOk());

  EXPECT_EQ(backend.keyCount(), 1u);
  EXPECT_EQ(backend.gaugePriorCount(), 1u);
  EXPECT_EQ(backend.externalConstraintCount(), 1u);
}

TEST(GtsamBackendContract, GaugePriorIsCreatedOnceAndIsNotExternal) {
  GtsamBackend backend;
  startBackend(backend);

  ASSERT_TRUE(backend.addKeyframe(frame(10)).isOk());
  ASSERT_TRUE(backend.addKeyframe(frame(20, 1.0)).isOk());

  EXPECT_EQ(backend.keyCount(), 2u);
  EXPECT_EQ(backend.gaugePriorCount(), 1u);
  EXPECT_EQ(backend.externalConstraintCount(), 0u);
}

TEST(GtsamBackendContract, RejectsInvalidReferencesAndMeasurements) {
  GtsamBackend backend;
  startBackend(backend);
  ASSERT_TRUE(backend.addKeyframe(frame(1)).isOk());
  ASSERT_TRUE(backend.addKeyframe(frame(2, 1.0)).isOk());

  EXPECT_EQ(backend.addConstraint(
                constraint(ConstraintType::Odometry, 1, 99))
                .code,
            ErrorCode::InvalidData);
  EXPECT_EQ(backend.addConstraint(
                constraint(ConstraintType::Loop, 1, 1))
                .code,
            ErrorCode::InvalidData);

  RelativeConstraint non_finite =
      constraint(ConstraintType::Odometry, 1, 2);
  non_finite.T_from_to.t.x() =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(backend.addConstraint(non_finite).code, ErrorCode::InvalidData);

  RelativeConstraint non_symmetric =
      constraint(ConstraintType::Odometry, 1, 2);
  non_symmetric.information(0, 1) = 0.5;
  EXPECT_EQ(backend.addConstraint(non_symmetric).code,
            ErrorCode::InvalidData);

  RelativeConstraint non_positive =
      constraint(ConstraintType::Odometry, 1, 2);
  non_positive.information(0, 0) = 0.0;
  EXPECT_EQ(backend.addConstraint(non_positive).code,
            ErrorCode::InvalidData);
  EXPECT_EQ(backend.externalConstraintCount(), 0u);
}

TEST(GtsamBackendContract, SuccessfulOptimizationIncrementsRevisionByOne) {
  GtsamBackend backend;
  startBackend(backend);
  ASSERT_TRUE(backend.addKeyframe(frame(42, 4.2)).isOk());

  const auto first = backend.optimize();
  const auto second = backend.optimize();

  ASSERT_TRUE(first.ok());
  ASSERT_TRUE(second.ok());
  EXPECT_EQ(first.value->revision_id, 1u);
  EXPECT_EQ(second.value->revision_id, 2u);
  ASSERT_EQ(second.value->T_map_base_by_keyframe.size(), 1u);
  EXPECT_TRUE(second.value->T_map_base_by_keyframe.count(42u));
}

TEST(GtsamBackendContract, RejectsDataAccessFromAnotherExecutionContext) {
  GtsamBackend backend;
  startBackend(backend);
  ASSERT_TRUE(backend.addKeyframe(frame(1)).isOk());

  auto result = std::async(std::launch::async, [&backend]() {
    return backend.addKeyframe(frame(2, 1.0));
  });

  EXPECT_EQ(result.get().code, ErrorCode::InvalidState);
  EXPECT_EQ(backend.keyCount(), 1u);
}
