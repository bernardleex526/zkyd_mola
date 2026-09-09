#include "zkyd_mola/registration_open3d/open3d_gicp_registration.hpp"
#include "zkyd_mola/core/uncertainty.hpp"

#include <open3d/geometry/PointCloud.h>
#include <open3d/pipelines/registration/GeneralizedICP.h>
#include <open3d/pipelines/registration/Registration.h>

#include <Eigen/Eigenvalues>

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
#include <pluginlib/class_list_macros.hpp>
#endif

#include <cmath>
#include <cstdint>
#include <exception>
#include <mutex>
#include <string>
#include <utility>

namespace zkyd {
namespace {

Status error(ErrorCode code, const char* operation, std::string message) {
  return Status::error(code, "open3d_gicp_registration", operation,
                       std::move(message));
}

open3d::geometry::PointCloud toOpen3d(const PointCloud& cloud) {
  open3d::geometry::PointCloud converted;
  converted.points_.reserve(cloud.points.size());
  for (const PointXYZI& point : cloud.points) {
    converted.points_.emplace_back(point.x, point.y, point.z);
  }
  return converted;
}

bool stabilizeInformation(Matrix6d& information) {
  constexpr double kMinimumEigenvalue = 1e-3;
  constexpr double kMaximumEigenvalue = 1e6;
  information = (0.5 * (information + information.transpose())).eval();
  if (!information.allFinite()) {
    return false;
  }
  Eigen::SelfAdjointEigenSolver<Matrix6d> eigen_solver(information);
  if (eigen_solver.info() != Eigen::Success ||
      !eigen_solver.eigenvalues().allFinite() ||
      !eigen_solver.eigenvectors().allFinite()) {
    return false;
  }
  const Eigen::Matrix<double, 6, 1> eigenvalues =
      eigen_solver.eigenvalues()
          .cwiseMax(kMinimumEigenvalue)
          .cwiseMin(kMaximumEigenvalue);
  information = eigen_solver.eigenvectors() * eigenvalues.asDiagonal() *
                eigen_solver.eigenvectors().transpose();
  information = (0.5 * (information + information.transpose())).eval();
  return validateInformation(information).isOk();
}

}  // namespace

struct Open3dGicpRegistration::Impl {
  mutable std::mutex mutex;
  bool configured = false;
  bool active = false;
  double max_correspondence_distance_m = 1.0;
  double min_overlap = 0.2;
  double max_fitness = 0.3;
  std::int64_t max_iterations = 64;
  double relative_fitness = 1e-6;
  double relative_rmse = 1e-6;
  double voxel_downsample_m = 0.0;
  ModuleHealth module_health;
};

Open3dGicpRegistration::Open3dGicpRegistration()
    : impl_(std::make_unique<Impl>()) {}
Open3dGicpRegistration::~Open3dGicpRegistration() = default;

Status Open3dGicpRegistration::configure(const ParameterMap& parameters) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return error(ErrorCode::InvalidState, "configure",
                 "cannot configure active registration");
  }

  double max_distance = 1.0;
  double min_overlap = 0.2;
  double max_fitness = 0.3;
  std::int64_t max_iterations = 64;
  double relative_fitness = 1e-6;
  double relative_rmse = 1e-6;
  double voxel_downsample_m = 0.0;
  const auto read_double = [&](const char* name, double& destination) {
    const auto iterator = parameters.find(name);
    if (iterator == parameters.end()) return true;
    const auto* value = std::get_if<double>(&iterator->second);
    if (value == nullptr) return false;
    destination = *value;
    return true;
  };
  const auto read_integer = [&](const char* name, std::int64_t& destination) {
    const auto iterator = parameters.find(name);
    if (iterator == parameters.end()) return true;
    const auto* value = std::get_if<std::int64_t>(&iterator->second);
    if (value == nullptr) return false;
    destination = *value;
    return true;
  };
  if (!read_double("max_correspondence_distance_m", max_distance) ||
      !read_double("min_overlap", min_overlap) ||
      !read_double("max_fitness", max_fitness) ||
      !read_integer("max_iterations", max_iterations) ||
      !read_double("relative_fitness", relative_fitness) ||
      !read_double("relative_rmse", relative_rmse) ||
      !read_double("voxel_downsample_m", voxel_downsample_m) ||
      !std::isfinite(max_distance) || max_distance <= 0.0 ||
      !std::isfinite(min_overlap) || min_overlap < 0.0 || min_overlap > 1.0 ||
      !std::isfinite(max_fitness) || max_fitness < 0.0 || max_iterations <= 0 ||
      !std::isfinite(relative_fitness) || relative_fitness < 0.0 ||
      !std::isfinite(relative_rmse) || relative_rmse < 0.0 ||
      !std::isfinite(voxel_downsample_m) || voxel_downsample_m < 0.0) {
    return error(ErrorCode::InvalidConfig, "configure",
                 "invalid generalized ICP parameters");
  }
  impl_->max_correspondence_distance_m = max_distance;
  impl_->min_overlap = min_overlap;
  impl_->max_fitness = max_fitness;
  impl_->max_iterations = max_iterations;
  impl_->relative_fitness = relative_fitness;
  impl_->relative_rmse = relative_rmse;
  impl_->voxel_downsample_m = voxel_downsample_m;
  impl_->configured = true;
  return Status::okStatus();
}

Status Open3dGicpRegistration::resetSession() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active) {
    return error(ErrorCode::InvalidState, "resetSession",
                 "registration must be configured and inactive");
  }
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status Open3dGicpRegistration::start() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active) {
    return error(ErrorCode::InvalidState, "start",
                 "registration cannot be started");
  }
  impl_->active = true;
  return Status::okStatus();
}

Status Open3dGicpRegistration::stop() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->active) {
    return error(ErrorCode::InvalidState, "stop", "registration is not active");
  }
  impl_->active = false;
  return Status::okStatus();
}

ModuleHealth Open3dGicpRegistration::health() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->module_health;
}

Result<RegistrationResult> Open3dGicpRegistration::align(
    const LocalMapFrame& current, const LocalSubmap& candidate,
    const Pose3D& initial_guess) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->active) {
    return Result<RegistrationResult>::failure(
        error(ErrorCode::InvalidState, "align", "registration is not active"));
  }
  if (current.local_cloud.points.size() < 6U ||
      candidate.points_in_anchor_frame.points.size() < 6U) {
    return Result<RegistrationResult>::failure(
        error(ErrorCode::InvalidData, "align", "point clouds are too small"));
  }
  if (const Status status = validatePointCloud(current.local_cloud);
      !status.isOk()) {
    return Result<RegistrationResult>::failure(
        error(status.code, "align", status.message));
  }
  if (const Status status =
          validatePointCloud(candidate.points_in_anchor_frame);
      !status.isOk()) {
    return Result<RegistrationResult>::failure(
        error(status.code, "align", status.message));
  }
  if (const Status status = validatePose(initial_guess); !status.isOk()) {
    return Result<RegistrationResult>::failure(
        error(status.code, "align", status.message));
  }

  try {
    auto source = toOpen3d(current.local_cloud);
    auto target = toOpen3d(candidate.points_in_anchor_frame);
    if (impl_->voxel_downsample_m > 0.0) {
      source = *source.VoxelDownSample(impl_->voxel_downsample_m);
      target = *target.VoxelDownSample(impl_->voxel_downsample_m);
    }
    const open3d::pipelines::registration::ICPConvergenceCriteria criteria(
        impl_->relative_fitness, impl_->relative_rmse,
        static_cast<int>(impl_->max_iterations));
    const auto result =
        open3d::pipelines::registration::RegistrationGeneralizedICP(
            source, target, impl_->max_correspondence_distance_m,
            initial_guess.toIsometry().matrix(),
            open3d::pipelines::registration::
                TransformationEstimationForGeneralizedICP{},
            criteria);

    RegistrationResult converted;
    converted.fitness = result.inlier_rmse_;
    converted.overlap = result.fitness_;
    converted.converged = result.correspondence_set_.size() >= 6U &&
                          std::isfinite(converted.fitness) &&
                          converted.fitness <= impl_->max_fitness &&
                          std::isfinite(converted.overlap) &&
                          converted.overlap >= impl_->min_overlap;
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.matrix() = result.transformation_;
    converted.T_candidate_current = Pose3D::fromIsometry(transform);
    if (converted.converged) {
      converted.information =
          open3d::pipelines::registration::GetInformationMatrixFromPointClouds(
              source, target, impl_->max_correspondence_distance_m,
              result.transformation_);
      if (stabilizeInformation(converted.information)) {
        // Open3D accumulates target-frame left perturbations; BetweenFactor
        // uses Local(measured, predicted), a right perturbation at measured.
        const auto right = rightTangentInformation(converted.T_candidate_current,
                                                    converted.information);
        if (!right.ok()) {
          return Result<RegistrationResult>::failure(right.status);
        }
        converted.information = *right.value;
        // Translation in the adjoint can expand the spectrum again. Enforce
        // the public bounds in the tangent actually consumed by the backend.
        converted.converged = stabilizeInformation(converted.information);
      } else converted.converged = false;
      if (!converted.converged) converted.information = Matrix6d::Identity();
    } else {
      converted.information = Matrix6d::Identity();
    }
    return Result<RegistrationResult>::success(std::move(converted));
  } catch (const std::exception& exception) {
    return Result<RegistrationResult>::failure(
        error(ErrorCode::DependencyFailure, "align", exception.what()));
  }
}

}  // namespace zkyd

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
PLUGINLIB_EXPORT_CLASS(zkyd::Open3dGicpRegistration, zkyd::RegistrationPlugin)
#endif
