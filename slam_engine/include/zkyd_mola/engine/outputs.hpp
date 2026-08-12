#pragma once

#include <optional>
#include <vector>

#include "zkyd_mola/core/types.hpp"
#include "zkyd_mola/engine/metrics.hpp"
#include "zkyd_mola/engine/session_state.hpp"

namespace zkyd {

struct EngineOutputSnapshot {
  SessionState session_state;
  EngineMetrics metrics;
  std::vector<LocalMapFrame> committed_frames;
  std::vector<RelativeConstraint> accepted_loop_constraints;
  std::optional<TrajectoryRevision> trajectory;
  std::optional<MapRevision> map;
  std::optional<OccupancyGrid2D> occupancy;
  bool graph_dirty = false;
};

}  // namespace zkyd
