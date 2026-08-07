#pragma once
#include "slam_core/datatypes.hpp"
#include <Eigen/Dense>
#include <optional>
#include <vector>

namespace zkyd {

struct ScanContextParams {
  int n_rings = 20;
  int n_sectors = 60;
  double max_radius = 80.0;
  double score_threshold = 0.6;
  double min_ts_gap = 5.0;  // 候选与查询帧最小时间差（运动学防假）
};

struct ContextCandidate {
  double ts;
  double score;
};

class ScanContextIndex {
 public:
  void configure(const ScanContextParams& p) { params_ = p; }
  void add(double ts, const PointCloud& cloud);
  std::optional<ContextCandidate> query(double ts, const PointCloud& cloud) const;
  double similarity(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) const;
  Eigen::MatrixXd computeContext(const PointCloud& cloud) const;
  size_t size() const { return entries_.size(); }

 private:
  struct Entry {
    double ts;
    Eigen::MatrixXd context;
  };
  ScanContextParams params_;
  std::vector<Entry> entries_;
};

}  // namespace zkyd
