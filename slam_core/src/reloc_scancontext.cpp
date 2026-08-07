#include "slam_core/reloc_scancontext.hpp"

namespace zkyd {

void ScanContextReloc::configure(const YAML::Node& cfg) {
  if (cfg["n_rings"]) params_.n_rings = cfg["n_rings"].as<int>();
  if (cfg["n_sectors"]) params_.n_sectors = cfg["n_sectors"].as<int>();
  if (cfg["max_radius"]) params_.max_radius = cfg["max_radius"].as<double>();
  if (cfg["score_threshold"]) params_.score_threshold = cfg["score_threshold"].as<double>();
  if (cfg["min_ts_gap"]) params_.min_ts_gap = cfg["min_ts_gap"].as<double>();
  if (cfg["min_query_interval"]) min_query_interval_ = cfg["min_query_interval"].as<double>();
  index_.configure(params_);
}

void ScanContextReloc::start() { last_query_ts_ = -1.0; }

void ScanContextReloc::stop() {}

void ScanContextReloc::feedLMR(const LMR& lmr) {
  index_.add(lmr.pose.timestamp, lmr.cloud);
  pose_by_ts_[lmr.pose.timestamp] = lmr.pose;
}

void ScanContextReloc::query(const LMR& lmr) {
  if (lmr.pose.timestamp - last_query_ts_ < min_query_interval_) return;
  last_query_ts_ = lmr.pose.timestamp;

  auto cand = index_.query(lmr.pose.timestamp, lmr.cloud);
  if (!cand) return;

  RelativeConstraint c;
  c.type = ConstraintType::LOOP;
  c.ts_from = cand->ts;
  c.ts_to = lmr.pose.timestamp;
  c.delta = Pose3D{};  // Phase 1：重访位姿近似相同；Phase 2 由 ICP 精配准替换
  c.info = Eigen::Matrix<double, 6, 6>::Identity() * (100.0 * cand->score);
  emitConstraint(c);
}

}  // namespace zkyd
