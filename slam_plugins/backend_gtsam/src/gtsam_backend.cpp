#include "zkyd_mola/backend_gtsam/gtsam_backend.hpp"

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
#include <pluginlib/class_list_macros.hpp>
#endif

#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>

namespace zkyd {
namespace {

Status error(ErrorCode code, const char* operation, std::string message) {
  return Status::error(code, "gtsam_backend", operation, std::move(message));
}

Status invalidState(const char* operation, const char* message) {
  return error(ErrorCode::InvalidState, operation, message);
}

gtsam::Pose3 toGtsam(const Pose3D& pose) {
  return gtsam::Pose3(gtsam::Rot3(pose.q),
                      gtsam::Point3(pose.t.x(), pose.t.y(), pose.t.z()));
}

Pose3D fromGtsam(const gtsam::Pose3& pose) {
  Pose3D result;
  result.q = Eigen::Quaterniond(pose.rotation().toQuaternion());
  result.t = Eigen::Vector3d(pose.translation().x(), pose.translation().y(),
                             pose.translation().z());
  return result;
}

gtsam::Matrix informationMatrix(const Matrix6d& information) {
  gtsam::Matrix result(6, 6);
  for (int row = 0; row < 6; ++row) {
    for (int column = 0; column < 6; ++column) {
      result(row, column) = information(row, column);
    }
  }
  return result;
}

gtsam::Key graphKey(KeyframeId id) {
  return gtsam::Symbol('x', id);
}

}  // namespace

struct GtsamBackend::Impl {
  mutable std::mutex access_mutex;
  bool configured = false;
  bool active = false;
  ModuleHealth module_health;
  std::optional<std::thread::id> data_thread;
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values estimates;
  std::set<KeyframeId> keyframe_ids;
  std::size_t gauge_prior_count = 0;
  std::size_t external_constraint_count = 0;
  RevisionId revision_id = 0;
  double loop_robust_scale = 1.0;

  Status claimDataThread(const char* operation) {
    if (!active) {
      return invalidState(operation, "backend is not active");
    }
    const std::thread::id current = std::this_thread::get_id();
    if (!data_thread.has_value()) {
      data_thread = current;
    } else if (*data_thread != current) {
      return invalidState(operation,
                          "backend data access changed execution context");
    }
    return Status::okStatus();
  }

  void clearSession() {
    graph = gtsam::NonlinearFactorGraph{};
    estimates = gtsam::Values{};
    keyframe_ids.clear();
    gauge_prior_count = 0;
    external_constraint_count = 0;
    revision_id = 0;
    data_thread.reset();
    module_health = ModuleHealth{};
  }
};

GtsamBackend::GtsamBackend() : impl_(std::make_unique<Impl>()) {}
GtsamBackend::~GtsamBackend() = default;

Status GtsamBackend::configure(const ParameterMap& parameters) {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  if (impl_->active) {
    return invalidState("configure", "cannot configure an active backend");
  }
  double loop_robust_scale = 1.0;
  const auto found = parameters.find("loop_robust_scale");
  if (found != parameters.end()) {
    const auto* value = std::get_if<double>(&found->second);
    if (value == nullptr || !std::isfinite(*value) || *value <= 0.0) {
      return error(ErrorCode::InvalidConfig, "configure",
                   "loop_robust_scale must be a positive finite double");
    }
    loop_robust_scale = *value;
  }
  impl_->loop_robust_scale = loop_robust_scale;
  impl_->configured = true;
  return Status::okStatus();
}

Status GtsamBackend::resetSession() {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  if (!impl_->configured || impl_->active) {
    return invalidState("resetSession",
                        "backend must be configured and inactive");
  }
  impl_->clearSession();
  return Status::okStatus();
}

Status GtsamBackend::start() {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  if (!impl_->configured || impl_->active) {
    return invalidState("start", "backend cannot be started");
  }
  impl_->active = true;
  return Status::okStatus();
}

Status GtsamBackend::stop() {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  if (!impl_->active) {
    return invalidState("stop", "backend is not active");
  }
  impl_->active = false;
  return Status::okStatus();
}

ModuleHealth GtsamBackend::health() const {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  return impl_->module_health;
}

Status GtsamBackend::addKeyframe(const LocalMapFrame& frame) {
  std::unique_lock<std::mutex> lock(impl_->access_mutex, std::try_to_lock);
  if (!lock.owns_lock()) {
    return invalidState("addKeyframe", "concurrent backend access");
  }
  if (const Status status = impl_->claimDataThread("addKeyframe");
      !status.isOk()) {
    return status;
  }
  if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
    return error(status.code, "addKeyframe", status.message);
  }
  if (impl_->keyframe_ids.count(frame.keyframe_id) != 0U) {
    return error(ErrorCode::InvalidData, "addKeyframe",
                 "duplicate keyframe id");
  }

  try {
    const gtsam::Key key = graphKey(frame.keyframe_id);
    impl_->estimates.insert(key, toGtsam(frame.T_odom_base));
    impl_->keyframe_ids.insert(frame.keyframe_id);
    if (impl_->gauge_prior_count == 0U) {
      const auto noise = gtsam::noiseModel::Gaussian::Information(
          gtsam::I_6x6 * 1e6);
      impl_->graph.addPrior(key, toGtsam(frame.T_odom_base), noise);
      ++impl_->gauge_prior_count;
    }
    return Status::okStatus();
  } catch (const std::exception& exception) {
    return error(ErrorCode::InternalError, "addKeyframe", exception.what());
  }
}

Status GtsamBackend::addConstraint(
    const RelativeConstraint& constraint) {
  std::unique_lock<std::mutex> lock(impl_->access_mutex, std::try_to_lock);
  if (!lock.owns_lock()) {
    return invalidState("addConstraint", "concurrent backend access");
  }
  if (const Status status = impl_->claimDataThread("addConstraint");
      !status.isOk()) {
    return status;
  }
  if (const Status status = validateConstraint(constraint); !status.isOk()) {
    return error(status.code, "addConstraint", status.message);
  }

  if (constraint.type == ConstraintType::Prior) {
    if (impl_->keyframe_ids.count(constraint.to) == 0U) {
      return error(ErrorCode::InvalidData, "addConstraint",
                   "prior references an unknown keyframe");
    }
  } else {
    if (constraint.from == constraint.to) {
      return error(ErrorCode::InvalidData, "addConstraint",
                   "binary constraint has identical endpoints");
    }
    if (impl_->keyframe_ids.count(constraint.from) == 0U ||
        impl_->keyframe_ids.count(constraint.to) == 0U) {
      return error(ErrorCode::InvalidData, "addConstraint",
                   "constraint references an unknown keyframe");
    }
  }

  try {
    gtsam::SharedNoiseModel noise = gtsam::noiseModel::Gaussian::Information(
        informationMatrix(constraint.information));
    if (constraint.type == ConstraintType::Loop) {
      // Geometric verification can still accept aliases. Bound their influence
      // using the entire whitened six-dimensional residual as one block.
      noise = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Cauchy::Create(impl_->loop_robust_scale),
          noise);
    }
    if (constraint.type == ConstraintType::Prior) {
      impl_->graph.addPrior(graphKey(constraint.to),
                            toGtsam(constraint.T_from_to), noise);
    } else {
      impl_->graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
          graphKey(constraint.from), graphKey(constraint.to),
          toGtsam(constraint.T_from_to), noise));
    }
    ++impl_->external_constraint_count;
    return Status::okStatus();
  } catch (const std::exception& exception) {
    return error(ErrorCode::InternalError, "addConstraint",
                 exception.what());
  }
}

Result<TrajectoryRevision> GtsamBackend::optimize() {
  std::unique_lock<std::mutex> lock(impl_->access_mutex, std::try_to_lock);
  if (!lock.owns_lock()) {
    return Result<TrajectoryRevision>::failure(
        invalidState("optimize", "concurrent backend access"));
  }
  if (const Status status = impl_->claimDataThread("optimize");
      !status.isOk()) {
    return Result<TrajectoryRevision>::failure(status);
  }
  if (impl_->keyframe_ids.empty()) {
    return Result<TrajectoryRevision>::failure(error(
        ErrorCode::InvalidState, "optimize", "graph has no keyframes"));
  }

  try {
    gtsam::LevenbergMarquardtOptimizer optimizer(impl_->graph,
                                                 impl_->estimates);
    gtsam::Values optimized = optimizer.optimize();
    TrajectoryRevision result;
    result.revision_id = impl_->revision_id + 1;
    for (const KeyframeId id : impl_->keyframe_ids) {
      result.T_map_base_by_keyframe.emplace(
          id, fromGtsam(optimized.at<gtsam::Pose3>(graphKey(id))));
    }
    impl_->estimates = std::move(optimized);
    impl_->revision_id = result.revision_id;
    return Result<TrajectoryRevision>::success(std::move(result));
  } catch (const std::exception& exception) {
    return Result<TrajectoryRevision>::failure(
        error(ErrorCode::InternalError, "optimize", exception.what()));
  }
}

std::size_t GtsamBackend::keyCount() const {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  return impl_->keyframe_ids.size();
}

std::size_t GtsamBackend::gaugePriorCount() const {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  return impl_->gauge_prior_count;
}

std::size_t GtsamBackend::externalConstraintCount() const {
  std::lock_guard<std::mutex> lock(impl_->access_mutex);
  return impl_->external_constraint_count;
}

}  // namespace zkyd

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
PLUGINLIB_EXPORT_CLASS(zkyd::GtsamBackend, zkyd::BackendPlugin)
#endif
