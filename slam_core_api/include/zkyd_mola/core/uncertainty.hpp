#pragma once
#include "zkyd_mola/core/types.hpp"

namespace zkyd {
// Input covariances use [rotation, translation] in fixed odometry axes.
// Output uses the right tangent of T_previous_current (current-body axes).
// Cross-time covariance is unavailable: use independent endpoint propagation.
Result<Matrix6d> relativeOdometryInformation(const LocalMapFrame& previous,
                                            const LocalMapFrame& current);
// Convert a left-perturbation information matrix to the right tangent of T.
Result<Matrix6d> rightTangentInformation(const Pose3D& transform, const Matrix6d& left);
}  // namespace zkyd
