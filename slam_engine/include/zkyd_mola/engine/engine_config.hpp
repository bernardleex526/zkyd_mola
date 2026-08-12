#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/core/types.hpp"

namespace zkyd {

struct EngineConfig {
  TimestampNs max_lateness_ns = 100'000'000;
  std::size_t loop_queue_capacity = 32;
  std::size_t backend_queue_capacity = 64;
  std::size_t map_queue_capacity = 4;
  std::int64_t plugin_deadline_ms = 1000;
  double loop_max_fitness = 1.0;
  double loop_min_overlap = 0.1;
  double loop_max_translation_deviation_m = 3.0;
  double loop_max_rotation_deviation_rad = 0.75;
};

Status validateEngineConfig(const EngineConfig& config);
Result<EngineConfig> loadEngineConfig(const std::string& yaml_path);

}  // namespace zkyd
