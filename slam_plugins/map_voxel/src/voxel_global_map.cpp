#include "zkyd_mola/map_voxel/voxel_global_map.hpp"

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
#include <pluginlib/class_list_macros.hpp>
#endif

#include <cmath>
#include <limits>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace zkyd {
namespace {

Status error(ErrorCode code, const char* operation, std::string message) {
  return Status::error(code, "voxel_global_map", operation,
                       std::move(message));
}

Status invalidState(const char* operation, const char* message) {
  return error(ErrorCode::InvalidState, operation, message);
}

}  // namespace

struct VoxelGlobalMap::Impl {
  mutable std::mutex snapshot_mutex;
  mutable std::mutex operation_mutex;
  bool configured = false;
  bool active = false;
  double voxel_leaf_size_m = 0.1;
  std::string map_frame_ = "map";
  Pose3D T_base_cloud;
  ModuleHealth module_health;
  std::shared_ptr<const MapRevision> current_snapshot;
};

VoxelGlobalMap::VoxelGlobalMap() : impl_(std::make_unique<Impl>()) {}
VoxelGlobalMap::~VoxelGlobalMap() = default;

Status VoxelGlobalMap::configure(const ParameterMap& parameters) {
  std::lock_guard<std::mutex> operation_lock(impl_->operation_mutex);
  std::lock_guard<std::mutex> snapshot_lock(impl_->snapshot_mutex);
  if (impl_->active) {
    return invalidState("configure", "cannot configure an active map");
  }

  double leaf_size = 0.1;
  Pose3D extrinsic;
  if (const auto iterator = parameters.find("voxel_leaf_size_m");
      iterator != parameters.end()) {
    const double* value = std::get_if<double>(&iterator->second);
    if (value == nullptr || !std::isfinite(*value) || *value <= 0.0) {
      return error(ErrorCode::InvalidConfig, "configure",
                   "voxel_leaf_size_m must be a positive finite double");
    }
    leaf_size = *value;
  }
  std::string map_frame = "map";
  if (const auto iterator = parameters.find("map_frame");
      iterator != parameters.end()) {
    const std::string* value = std::get_if<std::string>(&iterator->second);
    if (value == nullptr || value->empty()) {
      return error(ErrorCode::InvalidConfig, "configure",
                   "map_frame must be a non-empty string");
    }
    map_frame = *value;
  }
  if (const auto iterator = parameters.find("t_base_cloud");
      iterator != parameters.end()) {
    const auto* values =
        std::get_if<std::vector<double>>(&iterator->second);
    if (values == nullptr || values->size() != 7U) {
      return error(ErrorCode::InvalidConfig, "configure",
                   "t_base_cloud must contain x y z qx qy qz qw");
    }
    extrinsic.t = Eigen::Vector3d((*values)[0], (*values)[1], (*values)[2]);
    extrinsic.q = Eigen::Quaterniond((*values)[6], (*values)[3],
                                    (*values)[4], (*values)[5]);
    if (const Status status = validatePose(extrinsic); !status.isOk()) {
      return error(ErrorCode::InvalidConfig, "configure", status.message);
    }
  }

  impl_->voxel_leaf_size_m = leaf_size;
  impl_->map_frame_ = map_frame;
  impl_->T_base_cloud = extrinsic;
  impl_->configured = true;
  return Status::okStatus();
}

Status VoxelGlobalMap::resetSession() {
  std::lock_guard<std::mutex> operation_lock(impl_->operation_mutex);
  std::lock_guard<std::mutex> snapshot_lock(impl_->snapshot_mutex);
  if (!impl_->configured || impl_->active) {
    return invalidState("resetSession",
                        "map must be configured and inactive");
  }
  impl_->current_snapshot.reset();
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status VoxelGlobalMap::start() {
  std::lock_guard<std::mutex> operation_lock(impl_->operation_mutex);
  std::lock_guard<std::mutex> snapshot_lock(impl_->snapshot_mutex);
  if (!impl_->configured || impl_->active) {
    return invalidState("start", "map cannot be started");
  }
  impl_->active = true;
  return Status::okStatus();
}

Status VoxelGlobalMap::stop() {
  std::lock_guard<std::mutex> operation_lock(impl_->operation_mutex);
  std::lock_guard<std::mutex> snapshot_lock(impl_->snapshot_mutex);
  if (!impl_->active) {
    return invalidState("stop", "map is not active");
  }
  impl_->active = false;
  return Status::okStatus();
}

ModuleHealth VoxelGlobalMap::health() const {
  std::lock_guard<std::mutex> lock(impl_->snapshot_mutex);
  return impl_->module_health;
}

Result<MapRevision> VoxelGlobalMap::rebuild(
    const std::vector<LocalMapFrame>& frames,
    const TrajectoryRevision& trajectory) {
  std::lock_guard<std::mutex> operation_lock(impl_->operation_mutex);
  double leaf_size = 0.0;
  Pose3D extrinsic;
  {
    std::lock_guard<std::mutex> snapshot_lock(impl_->snapshot_mutex);
    if (!impl_->active) {
      return Result<MapRevision>::failure(
          invalidState("rebuild", "map is not active"));
    }
    if (impl_->current_snapshot &&
        trajectory.revision_id == impl_->current_snapshot->revision_id) {
      return Result<MapRevision>::success(*impl_->current_snapshot);
    }
    if (impl_->current_snapshot &&
        trajectory.revision_id < impl_->current_snapshot->revision_id) {
      return Result<MapRevision>::failure(error(
          ErrorCode::InvalidData, "rebuild", "trajectory revision regressed"));
    }
    leaf_size = impl_->voxel_leaf_size_m;
    extrinsic = impl_->T_base_cloud;
  }

  PointCloud build_buffer;
  auto observations = std::make_shared<std::vector<ScanObservation>>();
  std::set<KeyframeId> frame_ids;
  for (const LocalMapFrame& frame : frames) {
    if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
      return Result<MapRevision>::failure(
          error(status.code, "rebuild", status.message));
    }
    if (!frame_ids.insert(frame.keyframe_id).second) {
      return Result<MapRevision>::failure(error(
          ErrorCode::InvalidData, "rebuild", "duplicate keyframe id"));
    }
    const auto pose_iterator =
        trajectory.T_map_base_by_keyframe.find(frame.keyframe_id);
    if (pose_iterator == trajectory.T_map_base_by_keyframe.end()) {
      return Result<MapRevision>::failure(error(
          ErrorCode::InvalidData, "rebuild",
          "trajectory is missing a keyframe pose"));
    }
    if (const Status status = validatePose(pose_iterator->second);
        !status.isOk()) {
      return Result<MapRevision>::failure(
          error(status.code, "rebuild", status.message));
    }

    const Eigen::Isometry3d T_map_cloud =
        pose_iterator->second.toIsometry() *
        (frame.cloud_frame == frame.base_frame
             ? Eigen::Isometry3d::Identity()
             : extrinsic.toIsometry());
    ScanObservation* observation = nullptr;
    if (frame.observation_origin) {
      observations->emplace_back();
      observation = &observations->back();
      observation->origin = T_map_cloud * *frame.observation_origin;
      if (!observation->origin.allFinite()) {
        return Result<MapRevision>::failure(error(
            ErrorCode::InvalidData, "rebuild", "transformed observation origin overflow"));
      }
      observation->returns.points.reserve(frame.local_cloud.points.size());
    }
    for (const PointXYZI& point : frame.local_cloud.points) {
      const Eigen::Vector3d transformed =
          T_map_cloud * Eigen::Vector3d(point.x, point.y, point.z);
      if (!transformed.allFinite() ||
          transformed.cwiseAbs().maxCoeff() > std::numeric_limits<float>::max()) {
        return Result<MapRevision>::failure(error(
            ErrorCode::InvalidData, "rebuild", "transformed return exceeds float32 coordinates"));
      }
      build_buffer.points.push_back(
          {static_cast<float>(transformed.x()),
           static_cast<float>(transformed.y()),
           static_cast<float>(transformed.z()), point.intensity});
      if (observation) observation->returns.points.push_back(build_buffer.points.back());
    }
  }

  MapRevision built;
  built.revision_id = trajectory.revision_id;
  built.frame_id = impl_->map_frame_;
  built.observations = std::move(observations);
  try {
    built.points = build_buffer.downsampleVoxel(leaf_size);
  } catch (const std::exception& exception) {
    return Result<MapRevision>::failure(
        error(ErrorCode::InternalError, "rebuild", exception.what()));
  }

  const auto published = std::make_shared<const MapRevision>(built);
  {
    std::lock_guard<std::mutex> snapshot_lock(impl_->snapshot_mutex);
    impl_->current_snapshot = published;
  }
  return Result<MapRevision>::success(std::move(built));
}

std::shared_ptr<const MapRevision> VoxelGlobalMap::snapshot() const {
  std::lock_guard<std::mutex> lock(impl_->snapshot_mutex);
  return impl_->current_snapshot;
}

}  // namespace zkyd

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
PLUGINLIB_EXPORT_CLASS(zkyd::VoxelGlobalMap, zkyd::GlobalMapPlugin)
#endif
