#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace zkyd {

struct Pose3D {
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  double timestamp = 0.0;
  std::string frame_id = "map";
  int source_id = -1;

  Eigen::Isometry3d toIsometry() const {
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    iso.linear() = q.toRotationMatrix();
    iso.translation() = t;
    return iso;
  }
  static Pose3D fromIsometry(const Eigen::Isometry3d& iso, double ts = 0.0) {
    Pose3D p;
    p.q = Eigen::Quaterniond(iso.linear());
    p.t = iso.translation();
    p.timestamp = ts;
    return p;
  }
  // this = other ⊕ rel
  Pose3D composedWith(const Pose3D& rel) const {
    return fromIsometry(toIsometry() * rel.toIsometry(), rel.timestamp);
  }
  // 返回 delta，满足 this = other ⊕ delta
  Pose3D relativeTo(const Pose3D& other) const {
    return fromIsometry(other.toIsometry().inverse() * toIsometry(), timestamp);
  }
};

struct PointXYZI {
  float x = 0.f, y = 0.f, z = 0.f, intensity = 0.f;
};

struct PointCloud {
  double timestamp = 0.0;
  std::string frame_id = "sensor";
  std::vector<PointXYZI> points;
  PointCloud downsampleVoxel(float leaf) const;  // impl in datatypes.cpp
};

struct LMR {
  Pose3D pose;
  PointCloud cloud;
  double map_quality = 1.0;
  std::string frame_id = "map";
};

enum class ConstraintType { ODOM = 0, LOOP = 1, PRIOR = 2 };

struct RelativeConstraint {
  ConstraintType type = ConstraintType::ODOM;
  double ts_from = 0.0;
  double ts_to = 0.0;
  Pose3D delta;  // from → to 的实测相对位姿
  Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Identity();
};

struct Trajectory {
  std::vector<Pose3D> poses;  // 按 timestamp 升序
  Pose3D interpolate(double ts) const;
};

}  // namespace zkyd
