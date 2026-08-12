#pragma once

#include <cstddef>

#include "zkyd_mola/core/plugin.hpp"

namespace zkyd {

struct EngineMetrics {
  std::size_t loop_queue_depth = 0;
  std::size_t backend_queue_depth = 0;
  std::size_t map_queue_depth = 0;
  std::size_t loop_query_dropped = 0;
  std::size_t loop_candidates = 0;
  std::size_t loop_registration_rejected = 0;
  HealthState detector_health = HealthState::Healthy;
  HealthState registration_health = HealthState::Healthy;
  HealthState backend_health = HealthState::Healthy;
  HealthState global_map_health = HealthState::Healthy;
  HealthState projection_health = HealthState::Healthy;
  Status last_error;
};

}  // namespace zkyd
