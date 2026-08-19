#include "zkyd_mola/detector_scancontext/scan_context_detector.hpp"

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
#include <pluginlib/class_list_macros.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace zkyd {
namespace {

Status error(ErrorCode code, const char* operation, std::string message) {
  return Status::error(code, "scan_context_detector", operation,
                       std::move(message));
}

}  // namespace

struct ScanContextDetector::Impl {
  bool configured = false;
  bool active = false;
  std::int64_t rings = 20;
  std::int64_t sectors = 60;
  std::int64_t min_keyframe_gap = 20;
  double max_radius_m = 80.0;
  double score_threshold = 0.6;
  std::int64_t max_candidates = 1;
  ModuleHealth module_health;

  struct Entry {
    Pose3D pose;
    std::vector<double> descriptor;
  };
  struct Match {
    double score = 0.0;
    std::int64_t sector_shift = 0;
  };
  std::map<KeyframeId, Entry> entries;

  std::vector<double> descriptor(const PointCloud& cloud) const {
    std::vector<double> result(static_cast<std::size_t>(rings * sectors), 0.0);
    const double pi = std::acos(-1.0);
    for (const PointXYZI& point : cloud.points) {
      const double radius = std::hypot(point.x, point.y);
      if (radius > max_radius_m) {
        continue;
      }
      const auto ring = std::min<std::int64_t>(
          rings - 1, static_cast<std::int64_t>(radius / max_radius_m * rings));
      const double angle = std::atan2(point.y, point.x);
      const double continuous_sector =
          (angle + pi) / (2.0 * pi) * static_cast<double>(sectors);
      const auto sector =
          static_cast<std::int64_t>(std::floor(continuous_sector + 1e-6)) %
          sectors;
      const std::size_t index =
          static_cast<std::size_t>(ring * sectors + sector);
      result[index] = std::max(result[index], static_cast<double>(point.z));
    }
    return result;
  }

  Match similarity(const std::vector<double>& first,
                   const std::vector<double>& second) const {
    Match best;
    for (std::int64_t shift = 0; shift < sectors; ++shift) {
      double dot = 0.0;
      double norm_first = 0.0;
      double norm_second = 0.0;
      for (std::int64_t ring = 0; ring < rings; ++ring) {
        for (std::int64_t sector = 0; sector < sectors; ++sector) {
          const std::size_t first_index =
              static_cast<std::size_t>(ring * sectors + sector);
          const std::size_t second_index = static_cast<std::size_t>(
              ring * sectors + (sector + shift) % sectors);
          dot += first[first_index] * second[second_index];
          norm_first += first[first_index] * first[first_index];
          norm_second += second[second_index] * second[second_index];
        }
      }
      if (norm_first > 0.0 && norm_second > 0.0) {
        const double score = dot / std::sqrt(norm_first * norm_second);
        if (score > best.score) {
          best.score = score;
          best.sector_shift = shift;
        }
      }
    }
    return best;
  }
};

ScanContextDetector::ScanContextDetector() : impl_(std::make_unique<Impl>()) {}
ScanContextDetector::~ScanContextDetector() = default;

Status ScanContextDetector::configure(const ParameterMap& parameters) {
  if (impl_->active) {
    return error(ErrorCode::InvalidState, "configure",
                 "cannot configure an active detector");
  }

  Impl candidate = *impl_;
  const auto read_integer = [&](const char* name, std::int64_t& value) {
    const auto iterator = parameters.find(name);
    if (iterator == parameters.end()) return true;
    const auto* configured = std::get_if<std::int64_t>(&iterator->second);
    if (configured == nullptr) return false;
    value = *configured;
    return true;
  };
  const auto read_double = [&](const char* name, double& value) {
    const auto iterator = parameters.find(name);
    if (iterator == parameters.end()) return true;
    const auto* configured = std::get_if<double>(&iterator->second);
    if (configured == nullptr) return false;
    value = *configured;
    return true;
  };
  if (!read_integer("rings", candidate.rings) ||
      !read_integer("sectors", candidate.sectors) ||
      !read_integer("min_keyframe_gap", candidate.min_keyframe_gap) ||
      !read_integer("max_candidates", candidate.max_candidates) ||
      !read_double("max_radius_m", candidate.max_radius_m) ||
      !read_double("score_threshold", candidate.score_threshold) ||
      candidate.rings <= 0 || candidate.sectors <= 0 ||
      candidate.min_keyframe_gap < 0 || candidate.max_candidates <= 0 ||
      !std::isfinite(candidate.max_radius_m) || candidate.max_radius_m <= 0.0 ||
      !std::isfinite(candidate.score_threshold) ||
      candidate.score_threshold < 0.0 || candidate.score_threshold > 1.0) {
    return error(ErrorCode::InvalidConfig, "configure",
                 "invalid scan context parameters");
  }
  candidate.configured = true;
  candidate.entries.clear();
  *impl_ = std::move(candidate);
  return Status::okStatus();
}

Status ScanContextDetector::resetSession() {
  if (!impl_->configured || impl_->active) {
    return error(ErrorCode::InvalidState, "resetSession",
                 "detector must be configured and inactive");
  }
  impl_->entries.clear();
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status ScanContextDetector::start() {
  if (!impl_->configured || impl_->active) {
    return error(ErrorCode::InvalidState, "start",
                 "detector cannot be started");
  }
  impl_->active = true;
  return Status::okStatus();
}

Status ScanContextDetector::stop() {
  if (!impl_->active) {
    return error(ErrorCode::InvalidState, "stop", "detector is not active");
  }
  impl_->active = false;
  return Status::okStatus();
}

ModuleHealth ScanContextDetector::health() const {
  return impl_->module_health;
}

Status ScanContextDetector::addFrame(const LocalMapFrame& frame) {
  if (!impl_->active) {
    return error(ErrorCode::InvalidState, "addFrame", "detector is not active");
  }
  if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
    return error(status.code, "addFrame", status.message);
  }
  if (impl_->entries.count(frame.keyframe_id) != 0U) {
    return error(ErrorCode::InvalidData, "addFrame", "duplicate keyframe id");
  }
  impl_->entries.emplace(
      frame.keyframe_id,
      Impl::Entry{frame.T_odom_base, impl_->descriptor(frame.local_cloud)});
  return Status::okStatus();
}

Result<std::vector<LoopCandidate>> ScanContextDetector::detect(
    const LocalMapFrame& frame) {
  if (!impl_->active) {
    return Result<std::vector<LoopCandidate>>::failure(
        error(ErrorCode::InvalidState, "detect", "detector is not active"));
  }
  if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
    return Result<std::vector<LoopCandidate>>::failure(
        error(status.code, "detect", status.message));
  }

  const std::vector<double> query = impl_->descriptor(frame.local_cloud);
  std::vector<LoopCandidate> candidates;
  for (const auto& entry : impl_->entries) {
    const KeyframeId gap = frame.keyframe_id > entry.first
                               ? frame.keyframe_id - entry.first
                               : entry.first - frame.keyframe_id;
    if (gap < static_cast<KeyframeId>(impl_->min_keyframe_gap)) {
      continue;
    }
    const Impl::Match match = impl_->similarity(query, entry.second.descriptor);
    if (match.score < impl_->score_threshold) {
      continue;
    }
    LoopCandidate candidate;
    candidate.keyframe_id = entry.first;
    candidate.descriptor_score = match.score;
    candidate.initial_guess.t = frame.T_odom_base.relativeTo(entry.second.pose).t;
    const double sector_angle =
        2.0 * std::acos(-1.0) / static_cast<double>(impl_->sectors);
    double yaw = static_cast<double>(match.sector_shift) * sector_angle;
    if (yaw > std::acos(-1.0)) {
      yaw -= 2.0 * std::acos(-1.0);
    }
    candidate.initial_guess.q =
        Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
    candidates.push_back(candidate);
  }
  std::sort(
      candidates.begin(), candidates.end(), [](const LoopCandidate& a,
                                               const LoopCandidate& b) {
        return a.descriptor_score > b.descriptor_score;
      });
  if (candidates.size() >
      static_cast<std::size_t>(impl_->max_candidates)) {
    candidates.resize(static_cast<std::size_t>(impl_->max_candidates));
  }
  return Result<std::vector<LoopCandidate>>::success(std::move(candidates));
}

}  // namespace zkyd

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
PLUGINLIB_EXPORT_CLASS(zkyd::ScanContextDetector, zkyd::LoopDetectorPlugin)
#endif
