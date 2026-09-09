#include "zkyd_mola/engine/submap_builder.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <utility>

namespace zkyd {
namespace {

Status invalid(std::string message) {
  return Status::error(ErrorCode::InvalidData, "submap_builder", "build",
                       std::move(message));
}

}  // namespace

SubmapBuilder::SubmapBuilder(std::size_t half_window)
    : half_window_(half_window) {}

Result<SubmapBuildResult> SubmapBuilder::build(
    const LoopCandidate& candidate, const LocalMapFrame& current,
    const std::vector<LocalMapFrame>& trajectory) const {
  if (const Status status = validateLocalMapFrame(current); !status.isOk()) {
    return Result<SubmapBuildResult>::failure(
        invalid("current keyframe is invalid: " + status.message));
  }
  if (const Status status = validatePose(candidate.initial_guess);
      !status.isOk()) {
    return Result<SubmapBuildResult>::failure(
        invalid("candidate initial guess is invalid: " + status.message));
  }

  const auto anchor = std::find_if(
      trajectory.begin(), trajectory.end(), [&](const auto& frame) {
        return frame.keyframe_id == candidate.keyframe_id;
      });
  if (anchor == trajectory.end()) {
    return Result<SubmapBuildResult>::failure(
        invalid("candidate anchor keyframe is absent from the trajectory"));
  }

  const std::size_t anchor_index =
      static_cast<std::size_t>(std::distance(trajectory.begin(), anchor));
  const std::size_t first =
      anchor_index > half_window_ ? anchor_index - half_window_ : 0U;
  const std::size_t last =
      std::min(trajectory.size(), anchor_index + half_window_ + 1U);

  SubmapBuildResult result;
  result.submap.anchor_keyframe_id = candidate.keyframe_id;
  result.submap.member_keyframes.reserve(last - first);
  std::set<KeyframeId> member_ids;
  const Eigen::Isometry3d T_odom_anchor = anchor->T_odom_base.toIsometry();
  for (std::size_t index = first; index < last; ++index) {
    const LocalMapFrame& member = trajectory[index];
    if (const Status status = validateLocalMapFrame(member); !status.isOk()) {
      return Result<SubmapBuildResult>::failure(
          invalid("submap member is invalid: " + status.message));
    }
    if (member.local_cloud.points.empty()) {
      return Result<SubmapBuildResult>::failure(
          invalid("submap member has no point cloud"));
    }
    if (!member_ids.insert(member.keyframe_id).second) {
      return Result<SubmapBuildResult>::failure(
          invalid("submap member keyframe is duplicated"));
    }

    result.submap.member_keyframes.push_back(member.keyframe_id);
    const Eigen::Isometry3d T_anchor_member =
        T_odom_anchor.inverse() * member.T_odom_base.toIsometry();
    result.submap.points_in_anchor_frame.points.reserve(
        result.submap.points_in_anchor_frame.points.size() +
        member.local_cloud.points.size());
    for (const PointXYZI& point : member.local_cloud.points) {
      const Eigen::Vector3d transformed =
          T_anchor_member * Eigen::Vector3d{point.x, point.y, point.z};
      result.submap.points_in_anchor_frame.points.push_back(
          {static_cast<float>(transformed.x()),
           static_cast<float>(transformed.y()),
           static_cast<float>(transformed.z()), point.intensity});
    }
  }

  const Pose3D odometry_guess =
      current.T_odom_base.relativeTo(anchor->T_odom_base);
  const Eigen::Matrix3d descriptor_rotation =
      candidate.initial_guess.q.toRotationMatrix();
  const double descriptor_yaw =
      std::atan2(descriptor_rotation(1, 0), descriptor_rotation(0, 0));
  const Eigen::Matrix3d odometry_rotation = odometry_guess.q.toRotationMatrix();
  const double odometry_yaw =
      std::atan2(odometry_rotation(1, 0), odometry_rotation(0, 0));
  // ScanContext estimates heading only. Retain the measured tilt instead of
  // flattening a six-degree-of-freedom lidar scan before GICP.
  result.initial_guess.q = Eigen::Quaterniond(
      Eigen::AngleAxisd(descriptor_yaw - odometry_yaw, Eigen::Vector3d::UnitZ())) *
      odometry_guess.q;
  result.initial_guess.t = odometry_guess.t;
  return Result<SubmapBuildResult>::success(std::move(result));
}

}  // namespace zkyd
