#include "slam_core/dummy_map.hpp"

namespace zkyd {

void DummyGlobalMap::update(const Trajectory& traj, const std::vector<LMR>& lmrs) {
  last_traj_ = traj;
  for (const auto& lmr : lmrs) {
    const Eigen::Isometry3d T = lmr.pose.toIsometry();
    for (const auto& p : lmr.cloud.points) {
      const Eigen::Vector3d pw = T * Eigen::Vector3d(p.x, p.y, p.z);
      cloud_.points.push_back({float(pw.x()), float(pw.y()), float(pw.z()), 0.f});
    }
  }
  cloud_ = cloud_.downsampleVoxel(0.2f);
}

}  // namespace zkyd
