#include "zkyd_mola/core/types.hpp"

#include <cmath>
#include <map>
#include <stdexcept>
#include <tuple>

namespace zkyd {

Eigen::Isometry3d Pose3D::toIsometry() const {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = q.toRotationMatrix();
  transform.translation() = t;
  return transform;
}

Pose3D Pose3D::fromIsometry(const Eigen::Isometry3d& transform) {
  Pose3D pose;
  pose.q = Eigen::Quaterniond(transform.linear());
  pose.t = transform.translation();
  return pose;
}

Pose3D Pose3D::composedWith(const Pose3D& relative) const {
  return fromIsometry(toIsometry() * relative.toIsometry());
}

Pose3D Pose3D::relativeTo(const Pose3D& origin) const {
  return fromIsometry(origin.toIsometry().inverse() * toIsometry());
}

PointCloud PointCloud::downsampleVoxel(double leaf_size_m) const {
  if (!std::isfinite(leaf_size_m) || leaf_size_m <= 0.0) {
    throw std::invalid_argument("voxel leaf size must be finite and positive");
  }

  struct Accumulator {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double intensity = 0.0;
    std::size_t count = 0;
  };

  using VoxelKey = std::tuple<std::int64_t, std::int64_t, std::int64_t>;
  std::map<VoxelKey, Accumulator> voxels;
  for (const PointXYZI& point : points) {
    const VoxelKey key{
        static_cast<std::int64_t>(std::floor(point.x / leaf_size_m)),
        static_cast<std::int64_t>(std::floor(point.y / leaf_size_m)),
        static_cast<std::int64_t>(std::floor(point.z / leaf_size_m))};
    Accumulator& accumulator = voxels[key];
    accumulator.x += point.x;
    accumulator.y += point.y;
    accumulator.z += point.z;
    accumulator.intensity += point.intensity;
    ++accumulator.count;
  }

  PointCloud result;
  result.points.reserve(voxels.size());
  for (const auto& entry : voxels) {
    const Accumulator& accumulator = entry.second;
    const double divisor = static_cast<double>(accumulator.count);
    result.points.push_back(
        {static_cast<float>(accumulator.x / divisor),
         static_cast<float>(accumulator.y / divisor),
         static_cast<float>(accumulator.z / divisor),
         static_cast<float>(accumulator.intensity / divisor)});
  }
  return result;
}

}  // namespace zkyd
