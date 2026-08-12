#pragma once

#include "zkyd_mola/core/plugin.hpp"

#include <cstddef>

namespace zkyd {

struct EngineMetrics {
  std::size_t loop_query_dropped = 0;
  std::size_t loop_candidates = 0;
  std::size_t loop_registration_rejected = 0;
  HealthState detector_health = HealthState::Healthy;
  HealthState registration_health = HealthState::Healthy;
  HealthState backend_health = HealthState::Healthy;
  HealthState global_map_health = HealthState::Healthy;
  Status last_error;
};

}  // namespace zkyd
