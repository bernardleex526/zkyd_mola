#pragma once

#include <string>
#include <vector>
#include "zkyd_mola/core/types.hpp"

namespace zkyd {
inline Result<Pose3D> parseRigidTransform(const std::vector<double>& values,
                                         const std::string& parameter) {
  if (values.size() != 7U) {
    return Result<Pose3D>::failure(Status::error(
        ErrorCode::InvalidConfig, "frame_transform", "configure",
        parameter + " requires x y z qx qy qz qw"));
  }
  Pose3D pose;
  pose.t = Eigen::Vector3d(values[0], values[1], values[2]);
  pose.q = Eigen::Quaterniond(values[6], values[3], values[4], values[5]);
  const auto status = validatePose(pose);
  if (!status.isOk()) {
    return Result<Pose3D>::failure(Status::error(
        ErrorCode::InvalidConfig, "frame_transform", "configure",
        parameter + ": " + status.message));
  }
  return Result<Pose3D>::success(pose);
}
}  // namespace zkyd
