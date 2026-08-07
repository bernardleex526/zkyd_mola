#include "slam_core/scan_context.hpp"
#include <algorithm>
#include <cmath>

namespace zkyd {

Eigen::MatrixXd ScanContextIndex::computeContext(const PointCloud& cloud) const {
  Eigen::MatrixXd ctx = Eigen::MatrixXd::Zero(params_.n_rings, params_.n_sectors);
  for (const auto& p : cloud.points) {
    const double r = std::hypot(p.x, p.y);
    if (r > params_.max_radius) continue;
    const int ring =
        std::min(params_.n_rings - 1,
                 static_cast<int>(r / params_.max_radius * params_.n_rings));
    const double az = std::atan2(p.y, p.x);
    const int sec = static_cast<int>((az + M_PI) / (2.0 * M_PI) * params_.n_sectors) %
                    params_.n_sectors;
    if (p.z > ctx(ring, sec)) ctx(ring, sec) = p.z;  // 每 bin 取最大 z
  }
  return ctx;
}

double ScanContextIndex::similarity(const Eigen::MatrixXd& a,
                                    const Eigen::MatrixXd& b) const {
  const int ns = params_.n_sectors;
  double best_dist = 1e9;
  bool any = false;  // 是否存在至少一对参与环（环支撑完全不相交时为 false）
  for (int shift = 0; shift < ns; ++shift) {
    double dist = 0.0;
    int contrib = 0;  // 双方都非空的环数（按参与环归一化，防稀疏上下文虚高）
    for (int r = 0; r < params_.n_rings; ++r) {
      const double na = a.row(r).norm();
      const double nb = b.row(r).norm();
      if (na < 1e-12 || nb < 1e-12) continue;  // 空环跳过
      double dot = 0.0;
      for (int s = 0; s < ns; ++s) dot += a(r, s) * b(r, (s + shift) % ns);
      dist += 1.0 - dot / (na * nb);  // 环距离 ∈ [0,2]
      contrib++;
    }
    if (contrib > 0) {
      best_dist = std::min(best_dist, dist / contrib);
      any = true;
    }
  }
  if (!any) return 0.0;  // 无相似性证据 → 0（值域契约 similarity ∈ [−1,1]，禁止 −1e9 越界）
  return 1.0 - best_dist;  // 相似度：相同 → 1.0
}

void ScanContextIndex::add(double ts, const PointCloud& cloud) {
  entries_.push_back({ts, computeContext(cloud)});
}

std::optional<ContextCandidate> ScanContextIndex::query(double ts,
                                                        const PointCloud& cloud) const {
  const Eigen::MatrixXd ctx = computeContext(cloud);
  std::optional<ContextCandidate> best;
  for (const auto& e : entries_) {
    if (std::abs(e.ts - ts) < params_.min_ts_gap) continue;
    const double s = similarity(ctx, e.context);
    if (s >= params_.score_threshold && (!best || s > best->score)) {
      best = ContextCandidate{e.ts, s};
    }
  }
  return best;
}

}  // namespace zkyd
