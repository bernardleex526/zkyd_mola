#pragma once

#include "zkyd_mola/core/status.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace zkyd {

using KeyframeId = std::uint64_t;
using RevisionId = std::uint64_t;
using TimestampNs = std::int64_t;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

struct Pose3D {
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();

  Eigen::Isometry3d toIsometry() const;
  static Pose3D fromIsometry(const Eigen::Isometry3d& transform);
  Pose3D composedWith(const Pose3D& relative) const;
  Pose3D relativeTo(const Pose3D& origin) const;
};

struct PointXYZI {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
};

struct PointCloud {
  std::vector<PointXYZI> points;

  PointCloud downsampleVoxel(double leaf_size_m) const;
};

struct OdometryEstimate {
  TimestampNs timestamp_ns = 0;
  std::string odom_frame;
  std::string base_frame;
  Pose3D T_odom_base;
  Matrix6d covariance = Matrix6d::Identity();
  double quality = 1.0;
};

struct LocalMapFrame {
  KeyframeId keyframe_id = 0;
  TimestampNs timestamp_ns = 0;
  std::string odom_frame;
  std::string base_frame;
  std::string cloud_frame;
  Pose3D T_odom_base;
  PointCloud local_cloud;
  // Present only for single-scan returns; expressed in cloud_frame.
  std::optional<Eigen::Vector3d> observation_origin;
  Matrix6d odom_covariance = Matrix6d::Identity();
  double quality = 1.0;
};

enum class ConstraintType { Odometry, Loop, Prior };

struct RelativeConstraint {
  ConstraintType type = ConstraintType::Odometry;
  KeyframeId from = 0;
  KeyframeId to = 0;
  Pose3D T_from_to;
  Matrix6d information = Matrix6d::Identity();
  double score = 1.0;
};

struct TrajectoryRevision {
  RevisionId revision_id = 0;
  std::map<KeyframeId, Pose3D> T_map_base_by_keyframe;
};

struct ScanObservation {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  PointCloud returns;
};

struct MapRevision {
  RevisionId revision_id = 0;
  std::string frame_id = "map";
  PointCloud points;
  // Immutable map-frame observations from the same optimized trajectory revision.
  std::shared_ptr<const std::vector<ScanObservation>> observations;
};

struct OccupancyGrid2D {
  RevisionId revision_id = 0;
  std::string frame_id = "map";
  double resolution_m = 0.05;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  Pose3D origin;
  std::vector<std::int8_t> cells;
};

struct LoopCandidate {
  KeyframeId keyframe_id = 0;
  double descriptor_score = 0.0;
  Pose3D initial_guess;
};

struct LocalSubmap {
  KeyframeId anchor_keyframe_id = 0;
  std::vector<KeyframeId> member_keyframes;
  PointCloud points_in_anchor_frame;
};

struct RegistrationResult {
  bool converged = false;
  Pose3D T_candidate_current;
  Matrix6d information = Matrix6d::Identity();
  double fitness = 0.0;
  double overlap = 0.0;
};

Status validatePose(const Pose3D& pose);
Status validatePointCloud(const PointCloud& cloud);
Status validateCovariance(const Matrix6d& covariance);
Status validateInformation(const Matrix6d& information);
Status validateLocalMapFrame(const LocalMapFrame& frame);
Status validateConstraint(const RelativeConstraint& constraint);

}  // namespace zkyd
