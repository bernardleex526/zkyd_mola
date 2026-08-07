#include "slam_core/datatypes.hpp"
#include <algorithm>

namespace zkyd {

PointCloud PointCloud::downsampleVoxel(float leaf) const {
  PointCloud out;
  out.timestamp = timestamp;
  out.frame_id = frame_id;
  if (leaf <= 0.0f || points.empty()) return out;

  struct Key {
    int64_t x, y, z;
    bool operator==(const Key& o) const {
      return x == o.x && y == o.y && z == o.z;
    }
  };
  struct Hash {
    size_t operator()(const Key& k) const {
      return std::hash<int64_t>()(k.x) ^
             (std::hash<int64_t>()(k.y) << 1) ^
             (std::hash<int64_t>()(k.z) << 2);
    }
  };
  std::unordered_map<Key, std::pair<Eigen::Vector3d, double>, Hash> acc;
  auto keyOf = [&](float x, float y, float z) {
    return Key{int64_t(std::floor(x / leaf)),
               int64_t(std::floor(y / leaf)),
               int64_t(std::floor(z / leaf))};
  };
  for (const auto& p : points) {
    auto& [sum, cnt] = acc[keyOf(p.x, p.y, p.z)];
    sum += Eigen::Vector3d(p.x, p.y, p.z);
    cnt += 1.0;
  }
  out.points.reserve(acc.size());
  for (const auto& [key, val] : acc) {
    Eigen::Vector3d mean = val.first / val.second;
    out.points.push_back({float(mean.x()), float(mean.y()), float(mean.z()), 0.f});
  }
  return out;
}

Pose3D Trajectory::interpolate(double ts) const {
  if (poses.empty()) return Pose3D();
  if (ts <= poses.front().timestamp) return poses.front();
  if (ts >= poses.back().timestamp) return poses.back();
  for (size_t i = 0; i + 1 < poses.size(); ++i) {
    if (poses[i].timestamp <= ts && ts <= poses[i + 1].timestamp) {
      double t0 = poses[i].timestamp;
      double t1 = poses[i + 1].timestamp;
      double w = (t1 > t0) ? (ts - t0) / (t1 - t0) : 0.0;
      Pose3D r;
      r.q = poses[i].q.slerp(w, poses[i + 1].q);
      r.t = (1.0 - w) * poses[i].t + w * poses[i + 1].t;
      r.timestamp = ts;
      r.frame_id = poses[i + 1].frame_id;
      return r;
    }
  }
  return poses.back();
}

}  // namespace zkyd
