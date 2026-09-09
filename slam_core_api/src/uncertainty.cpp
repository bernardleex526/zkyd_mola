#include "zkyd_mola/core/uncertainty.hpp"
#include <Eigen/Eigenvalues>

namespace zkyd {
Result<Matrix6d> relativeOdometryInformation(const LocalMapFrame& previous,
                                            const LocalMapFrame& current) {
  if (previous.odom_frame != current.odom_frame ||
      previous.base_frame != current.base_frame) {
    return Result<Matrix6d>::failure(Status::error(
        ErrorCode::InvalidData, "odometry_uncertainty", "propagate",
        "relative odometry requires identical odometry and base frames"));
  }
  for (const auto* frame : {&previous, &current}) {
    if (const auto status = validatePose(frame->T_odom_base); !status.isOk())
      return Result<Matrix6d>::failure(status);
    if (const auto status = validateCovariance(frame->odom_covariance); !status.isOk())
      return Result<Matrix6d>::failure(status);
  }
  const Eigen::Matrix3d rotation = current.T_odom_base.q.toRotationMatrix().transpose();
  const Eigen::Vector3d delta = current.T_odom_base.t - previous.T_odom_base.t;
  Eigen::Matrix3d skew;
  skew << 0., -delta.z(), delta.y(), delta.z(), 0., -delta.x(), -delta.y(), delta.x(), 0.;
  Matrix6d first = Matrix6d::Zero();
  first.topLeftCorner<3,3>() = -rotation;
  first.bottomLeftCorner<3,3>() = rotation * skew;
  first.bottomRightCorner<3,3>() = -rotation;
  Matrix6d second = Matrix6d::Zero();
  second.topLeftCorner<3,3>() = rotation;
  second.bottomRightCorner<3,3>() = rotation;
  // A completely absent/zero covariance must not imply infinite certainty.
  const auto covariance = [](const Matrix6d& value) -> Matrix6d {
    return value.isZero(0.) ? Matrix6d::Identity() : value;
  };
  Matrix6d propagated = first * covariance(previous.odom_covariance) * first.transpose() +
                        second * covariance(current.odom_covariance) * second.transpose();
  propagated = (0.5 * (propagated + propagated.transpose())).eval();
  if (!propagated.allFinite()) {
    return Result<Matrix6d>::failure(Status::error(
        ErrorCode::InvalidData, "odometry_uncertainty", "propagate", "relative covariance overflow"));
  }
  Eigen::SelfAdjointEigenSolver<Matrix6d> solver(propagated);
  if (solver.info() != Eigen::Success ||
      !solver.eigenvalues().allFinite()) {
    return Result<Matrix6d>::failure(Status::error(
        ErrorCode::InvalidData, "odometry_uncertainty", "propagate", "relative covariance overflow"));
  }
  // Numerical regularization only; not a calibrated sensor noise model.
  const auto inverse = solver.eigenvalues().cwiseMax(1e-9).cwiseInverse().eval();
  Matrix6d information = solver.eigenvectors() * inverse.asDiagonal() * solver.eigenvectors().transpose();
  information = (0.5 * (information + information.transpose())).eval();
  if (const auto status = validateInformation(information); !status.isOk())
    return Result<Matrix6d>::failure(status);
  return Result<Matrix6d>::success(std::move(information));
}
Result<Matrix6d> rightTangentInformation(const Pose3D& transform, const Matrix6d& left) {
  if (const auto status = validatePose(transform); !status.isOk())
    return Result<Matrix6d>::failure(status);
  if (const auto status = validateInformation(left); !status.isOk())
    return Result<Matrix6d>::failure(status);
  const auto rotation = transform.q.toRotationMatrix();
  const auto& t = transform.t;
  Eigen::Matrix3d skew;
  skew << 0., -t.z(), t.y(), t.z(), 0., -t.x(), -t.y(), t.x(), 0.;
  Matrix6d adjoint = Matrix6d::Zero();
  adjoint.topLeftCorner<3,3>() = rotation;
  adjoint.bottomLeftCorner<3,3>() = skew * rotation;
  adjoint.bottomRightCorner<3,3>() = rotation;
  Matrix6d right = adjoint.transpose() * left * adjoint;
  right = (0.5 * (right + right.transpose())).eval();
  if (const auto status = validateInformation(right); !status.isOk())
    return Result<Matrix6d>::failure(status);
  return Result<Matrix6d>::success(std::move(right));
}
}  // namespace zkyd
