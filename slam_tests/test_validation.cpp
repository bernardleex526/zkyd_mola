#include <gtest/gtest.h>

#include "zkyd_mola/core/types.hpp"

#include <limits>

using namespace zkyd;

TEST(Validation, AcceptsFiniteNormalizedPose) {
  Pose3D pose;
  pose.t = Eigen::Vector3d(1.0, -2.0, 3.0);
  pose.q = Eigen::Quaterniond(
      Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()));

  EXPECT_EQ(validatePose(pose).code, ErrorCode::Ok);
}

TEST(Validation, RejectsNonFinitePose) {
  Pose3D pose;
  pose.t.x() = std::numeric_limits<double>::quiet_NaN();

  EXPECT_EQ(validatePose(pose).code, ErrorCode::InvalidData);
}

TEST(Validation, RejectsUnnormalizedQuaternionWithoutChangingIt) {
  Pose3D pose;
  pose.q = Eigen::Quaterniond(2.0, 0.0, 0.0, 0.0);
  const Eigen::Quaterniond before = pose.q;

  EXPECT_EQ(validatePose(pose).code, ErrorCode::InvalidData);
  EXPECT_DOUBLE_EQ(pose.q.w(), before.w());
}

TEST(Validation, RejectsNonSymmetricInformationMatrix) {
  Matrix6d information = Matrix6d::Identity();
  information(0, 1) = 0.25;

  EXPECT_EQ(validateInformation(information).code, ErrorCode::InvalidData);
}

TEST(Validation, RejectsNonPositiveDefiniteInformationMatrix) {
  Matrix6d information = Matrix6d::Identity();
  information(5, 5) = 0.0;

  EXPECT_EQ(validateInformation(information).code, ErrorCode::InvalidData);
}

TEST(Validation, RejectsNonFinitePointCloud) {
  PointCloud cloud;
  cloud.points.push_back({0.0F, std::numeric_limits<float>::infinity(),
                          0.0F, 1.0F});

  EXPECT_EQ(validatePointCloud(cloud).code, ErrorCode::InvalidData);
}

TEST(Validation, RejectsLocalMapFrameWithEmptyFrameNames) {
  LocalMapFrame frame;
  frame.keyframe_id = 1;
  frame.timestamp_ns = 100;
  frame.odom_frame = "odom";
  frame.base_frame = "";
  frame.cloud_frame = "lidar";

  EXPECT_EQ(validateLocalMapFrame(frame).code, ErrorCode::InvalidData);
}

TEST(Validation, RejectsConstraintWithInvalidInformation) {
  RelativeConstraint constraint;
  constraint.type = ConstraintType::Odometry;
  constraint.from = 1;
  constraint.to = 2;
  constraint.information = Matrix6d::Zero();

  EXPECT_EQ(validateConstraint(constraint).code, ErrorCode::InvalidData);
}
