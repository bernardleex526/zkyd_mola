#include "zkyd_mola/core/types.hpp"

#include <Eigen/Eigenvalues>

#include <cmath>
#include <string>

namespace zkyd {
namespace {

Status invalid(std::string operation, std::string message) {
  return Status::error(ErrorCode::InvalidData, "core_validation",
                       std::move(operation), std::move(message));
}

bool finite(double value) { return std::isfinite(value); }

bool symmetric(const Matrix6d& matrix) {
  return matrix.isApprox(matrix.transpose(), 1e-9);
}

}  // namespace

Status validatePose(const Pose3D& pose) {
  if (!pose.t.allFinite() || !pose.q.coeffs().allFinite()) {
    return invalid("validatePose", "pose contains a non-finite value");
  }
  const double norm = pose.q.norm();
  if (!finite(norm) || std::abs(norm - 1.0) > 1e-6) {
    return invalid("validatePose", "quaternion is not normalized");
  }
  return Status::okStatus();
}

Status validatePointCloud(const PointCloud& cloud) {
  for (const PointXYZI& point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(point.intensity)) {
      return invalid("validatePointCloud",
                     "point cloud contains a non-finite value");
    }
  }
  return Status::okStatus();
}

Status validateCovariance(const Matrix6d& covariance) {
  if (!covariance.allFinite()) {
    return invalid("validateCovariance", "covariance is not finite");
  }
  if (!symmetric(covariance)) {
    return invalid("validateCovariance", "covariance is not symmetric");
  }
  Eigen::SelfAdjointEigenSolver<Matrix6d> eigen_solver(covariance);
  if (eigen_solver.info() != Eigen::Success ||
      eigen_solver.eigenvalues().minCoeff() < -1e-9) {
    return invalid("validateCovariance",
                   "covariance is not positive semidefinite");
  }
  return Status::okStatus();
}

Status validateInformation(const Matrix6d& information) {
  if (!information.allFinite()) {
    return invalid("validateInformation", "information is not finite");
  }
  if (!symmetric(information)) {
    return invalid("validateInformation", "information is not symmetric");
  }
  Eigen::LLT<Matrix6d> factorization(information);
  if (factorization.info() != Eigen::Success ||
      (factorization.matrixL().toDenseMatrix().diagonal().array() <= 0.0)
          .any()) {
    return invalid("validateInformation",
                   "information is not positive definite");
  }
  return Status::okStatus();
}

Status validateLocalMapFrame(const LocalMapFrame& frame) {
  if (frame.observation_origin && !frame.observation_origin->allFinite()) {
    return invalid("validateLocalMapFrame", "observation origin is not finite");
  }
  if (frame.timestamp_ns < 0) {
    return invalid("validateLocalMapFrame", "timestamp is negative");
  }
  if (frame.odom_frame.empty() || frame.base_frame.empty() ||
      frame.cloud_frame.empty()) {
    return invalid("validateLocalMapFrame", "frame name is empty");
  }
  if (!finite(frame.quality) || frame.quality < 0.0 ||
      frame.quality > 1.0) {
    return invalid("validateLocalMapFrame", "quality is outside [0, 1]");
  }
  if (const Status status = validatePose(frame.T_odom_base); !status.isOk()) {
    return status;
  }
  if (const Status status = validatePointCloud(frame.local_cloud);
      !status.isOk()) {
    return status;
  }
  return validateCovariance(frame.odom_covariance);
}

Status validateConstraint(const RelativeConstraint& constraint) {
  if (!finite(constraint.score)) {
    return invalid("validateConstraint", "constraint score is not finite");
  }
  if (const Status status = validatePose(constraint.T_from_to);
      !status.isOk()) {
    return status;
  }
  return validateInformation(constraint.information);
}

}  // namespace zkyd
